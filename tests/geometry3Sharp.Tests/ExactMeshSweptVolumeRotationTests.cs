using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshSweptVolume with poses that turn (docs/algorithms/SWEPT_VOLUME_ALGORITHM.md). Known volumes, and a judge that shares no code with the library: its own winding number and
    /// distance to a triangle, at many times of the motion.
    /// </summary>
    public class ExactMeshSweptVolumeRotationTests
    {
        readonly Xunit.Abstractions.ITestOutputHelper output;

        public ExactMeshSweptVolumeRotationTests(Xunit.Abstractions.ITestOutputHelper output)
        {
            this.output = output;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return Prism(new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) }, new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) }, z0, z1);
        }

        static DMesh3 Prism(Vector2d[] loop, Index3i[] caps, double z0, double z1)
        {
            var m = new DMesh3(false, false, false);
            foreach (Vector2d p in loop) m.AppendVertex(new Vector3d(p.x, p.y, z0));
            foreach (Vector2d p in loop) m.AppendVertex(new Vector3d(p.x, p.y, z1));
            int n = loop.Length;
            foreach (Index3i t in caps) {
                m.AppendTriangle(t.a, t.c, t.b);
                m.AppendTriangle(n + t.a, n + t.b, n + t.c);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        // not convex, one diagonal of about 1.5
        static DMesh3 Ell()
        {
            return Prism(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0.375), new Vector2d(0.375, 0.375), new Vector2d(0.375, 1), new Vector2d(0, 1) },
                new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5) }, 0, 0.5);
        }

        static Quaterniond Turn(Vector3d axis, double angle)
        {
            Vector3d u = axis.Normalized;
            double s = Math.Sin(angle / 2);
            return new Quaterniond(s * u.x, s * u.y, s * u.z, Math.Cos(angle / 2));
        }

        // a turn about the z axis through the origin, with travel along it
        static Frame3d[] AboutZ(double angle, double travel, int count)
        {
            var poses = new Frame3d[count + 1];
            for (int i = 0; i <= count; ++i)
                poses[i] = new Frame3d(new Vector3d(0, 0, travel * i / count), Turn(Vector3d.AxisZ, angle * i / count));
            return poses;
        }

        // three poses about different axes, with travel
        static Frame3d[] Winding()
        {
            Quaterniond a = Turn(new Vector3d(1, 2, -1), 0.4), b = Turn(new Vector3d(-0.5, 1, 2), 0.7);
            return new[] { new Frame3d(new Vector3d(0.25, 0, 0), a), new Frame3d(new Vector3d(0.75, 0.5, 0.125), b * a), new Frame3d(new Vector3d(1.25, 0.25, 0.5), a * b * a) };
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static ExactMeshSweptVolume Swept(DMesh3 tool, IReadOnlyList<Frame3d> poses, double tolerance = 0.01)
        {
            var op = new ExactMeshSweptVolume(tool, poses) { Tolerance = tolerance };
            Assert.True(op.Compute(), op.Status + " " + op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.True(op.RoundingClean);
            double diagonal = tool.CachedBounds.DiagonalLength;
            Assert.InRange(op.MaxExcess, 0, tolerance * diagonal + op.MaxRoundingDrift + 1e-9 * diagonal);
            Assert.InRange(op.MaxRoundingDrift, 0, 1e-3 * diagonal);
            return op;
        }

        // ---------- the judge ----------

        sealed class Judge
        {
            readonly Vector3d[][] tris;

            public Judge(DMesh3 m)
            {
                tris = m.TriangleIndices().Select(t => {
                    Index3i f = m.GetTriangle(t);
                    return new[] { m.GetVertex(f.a), m.GetVertex(f.b), m.GetVertex(f.c) };
                }).ToArray();
            }

            public bool Inside(Vector3d p)
            {
                double sum = 0;
                foreach (Vector3d[] t in tris) {
                    Vector3d a = t[0] - p, b = t[1] - p, c = t[2] - p;
                    double la = a.Length, lb = b.Length, lc = c.Length;
                    sum += Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
                }
                return sum / (2 * Math.PI) > 0.5;
            }

            public double Distance(Vector3d p)
            {
                double best = double.MaxValue;
                foreach (Vector3d[] t in tris)
                    best = Math.Min(best, ToTriangle(p, t[0], t[1], t[2]));
                return best;
            }

            static double ToSegment(Vector3d p, Vector3d a, Vector3d b)
            {
                Vector3d d = b - a;
                double l = d.LengthSquared, s = l > 0 ? Math.Max(0, Math.Min(1, (p - a).Dot(d) / l)) : 0;
                return (p - (a + s * d)).Length;
            }

            static double ToTriangle(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
            {
                Vector3d n = (b - a).Cross(c - a);
                double l = n.Length;
                if (l > 0 && (b - a).Cross(p - a).Dot(n) >= 0 && (c - b).Cross(p - b).Dot(n) >= 0 && (a - c).Cross(p - c).Dot(n) >= 0)
                    return Math.Abs((p - a).Dot(n)) / l;
                return Math.Min(ToSegment(p, a, b), Math.Min(ToSegment(p, b, c), ToSegment(p, c, a)));
            }
        }

        // the position at time t in [0, 1] of the screw motion between two poses, by its definition: turned about the axis line, moved along it
        static Func<Vector3d, Vector3d> Moved(Frame3d from, Frame3d to, double t, bool back)
        {
            Quaterniond turn = to.Rotation * from.Rotation.Conjugate();
            if (turn.w < 0) turn = -turn;
            var v = new Vector3d(turn.x, turn.y, turn.z);
            double angle = 2 * Math.Atan2(v.Length, turn.w);
            Vector3d d = to.Origin - from.Origin, axis = v / v.Length;
            double travel = d.Dot(axis);
            Vector3d flat = d - travel * axis;
            // a point of the axis: the centre of the arc over flat
            Vector3d on = from.Origin + 0.5 * flat + 0.5 / Math.Tan(angle / 2) * axis.Cross(flat);
            Quaterniond q = Turn(axis, t * angle) * from.Rotation;
            Vector3d o = on + Turn(axis, t * angle) * (from.Origin - on) + t * travel * axis;
            if (back)
                return x => q.Conjugate() * (x - o);
            return x => q * x + o;
        }

        // how deep the moving tool sticks out of the result: corners and points between them, at the ends of the steps and at other times
        static double DeepestMiss(DMesh3 tool, IReadOnlyList<Frame3d> poses, DMesh3 result, int steps, int count = 400)
        {
            var judge = new Judge(result);
            var random = new Random(4711);
            int[] tris = tool.TriangleIndices().ToArray();
            double deepest = 0;
            for (int i = 0; i < count; ++i) {
                Index3i f = tool.GetTriangle(tris[random.Next(tris.Length)]);
                double u = i % 2 == 0 ? 0 : random.NextDouble(), v = i % 2 == 0 ? 0 : random.NextDouble() * (1 - u);
                Vector3d p = (1 - u - v) * tool.GetVertex(f.a) + u * tool.GetVertex(f.b) + v * tool.GetVertex(f.c);
                int leg = random.Next(poses.Count - 1);
                double t = i % 4 == 0 ? random.Next(steps + 1) / (double)steps : i % 4 == 2 ? (random.Next(steps) + 0.5) / steps : random.NextDouble();
                Vector3d x = Moved(poses[leg], poses[leg + 1], t, false)(p);
                if (!judge.Inside(x))
                    deepest = Math.Max(deepest, judge.Distance(x));
            }
            return deepest;
        }

        // how far corners of the result, and points of the space inside it, lie from the true sweep
        static double LargestExcess(DMesh3 tool, IReadOnlyList<Frame3d> poses, DMesh3 result, int count = 150)
        {
            var judge = new Judge(tool);
            var inResult = new Judge(result);
            var random = new Random(815);
            int[] vertices = result.VertexIndices().ToArray();
            AxisAlignedBox3d box = result.CachedBounds;
            const int Times = 60;
            double most = 0;
            for (int i = 0; i < count; ++i) {
                Vector3d x = result.GetVertex(vertices[random.Next(vertices.Length)]);
                if (i % 3 == 0) {
                    x = new Vector3d(box.Min.x + random.NextDouble() * box.Width, box.Min.y + random.NextDouble() * box.Height, box.Min.z + random.NextDouble() * box.Depth);
                    if (!inResult.Inside(x))
                        continue;
                }
                double best = double.MaxValue;
                for (int leg = 0; leg + 1 < poses.Count && best > 0; ++leg) {
                    Func<double, double> distance = t => {
                        Vector3d p = Moved(poses[leg], poses[leg + 1], t, true)(x);
                        return judge.Inside(p) ? 0 : judge.Distance(p);
                    };
                    double[] d = Enumerable.Range(0, Times + 1).Select(k => distance(k / (double)Times)).ToArray();
                    best = Math.Min(best, d.Min());
                    foreach (int k in Enumerable.Range(0, Times + 1).OrderBy(k => d[k]).Take(3)) {
                        double low = Math.Max(0, (k - 1) / (double)Times), high = Math.Min(1, (k + 1) / (double)Times);
                        for (int q = 0; q < 25 && best > 0; ++q) {
                            double a = low + 0.382 * (high - low), b = low + 0.618 * (high - low), da = distance(a), db = distance(b);
                            best = Math.Min(best, Math.Min(da, db));
                            if (da < db) high = b;
                            else low = a;
                        }
                    }
                }
                most = Math.Max(most, best);
            }
            return most;
        }

        // ---------- known volumes ----------

        // the unit box turned by a quarter about the z axis, through its middle: a cylinder. Beside the axis: a quarter ring, the box, and the caps between the box's outer face and the
        // circle through its outer corners
        const double RingOuter = 4.25;
        static double Caps { get { double a = Math.Asin(0.5 / Math.Sqrt(RingOuter)); return RingOuter * a - 1; } }

        static double ScrewVolume(double travel)
        {
            // a slice at height z is the square turned over the times at which the box is there; the notch between two outer corners fills up with the angle
            double half = Math.Asin(0.5 / Math.Sqrt(RingOuter)), sum = 0;
            const int N = 40000;
            for (int i = 0; i < N; ++i) {
                double z = (1 + travel) * (i + 0.5) / N, w = (Math.Min(1, z / travel) - Math.Max(0, (z - 1) / travel)) * Math.PI / 2, cap = Caps;
                if (w < 2 * half) {
                    double r = 2 / Math.Cos(w / 2);
                    cap = r * r * w / 2 - 4 * Math.Tan(w / 2) + w / 2 * (RingOuter - r * r);
                }
                sum += (1 + w / 2 * (RingOuter - 1) + cap) * (1 + travel) / N;
            }
            return sum;
        }

        [Fact]
        public void BoxAroundItsMiddle_IsACylinder()
        {
            DMesh3 box = Box(-0.5, -0.5, 0, 0.5, 0.5, 1);
            ExactMeshSweptVolume op = Swept(box, AboutZ(Math.PI / 2, 0, 1));
            Assert.InRange(Volume(op.Result), Math.PI / 2, 1.005 * Math.PI / 2);
            Assert.Equal(1, op.SegmentCount);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1.0)]
        public void BoxBesideTheAxis_HasTheKnownVolume(double travel)
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            double known = travel == 0 ? 1 + Math.PI / 4 * (RingOuter - 1) + Caps : ScrewVolume(travel);
            Frame3d[] poses = AboutZ(Math.PI / 2, travel, 1);
            ExactMeshSweptVolume op = Swept(box, poses);
            Assert.InRange(Volume(op.Result), known * (1 - 1e-6), known * 1.01);
            Assert.InRange(DeepestMiss(box, poses, op.Result, op.LargestStepCount), 0, op.MaxRoundingDrift + 1e-12);
            Assert.InRange(LargestExcess(box, poses, op.Result), 0, op.MaxExcess);
        }

        [Fact]
        public void FullTurn_ClosesToARing()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            ExactMeshSweptVolume op = Swept(box, AboutZ(2 * Math.PI, 0, 3));
            Assert.Equal(3, op.SegmentCount);
            double known = Math.PI * (RingOuter - 1);
            Assert.InRange(Volume(op.Result), known, 1.01 * known);
            Assert.Equal(0, op.Result.VertexCount - op.Result.EdgeCount + op.Result.TriangleCount);         // the hole of the ring
        }

        [Fact]
        public void SmallerTolerance_GivesASmallerSweepWithMorePieces()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            Frame3d[] poses = AboutZ(Math.PI / 4, 0, 1);
            double before = double.MaxValue;
            int hulls = 0;
            foreach (double tolerance in new[] { 0.1, 0.02, 0.004 }) {
                ExactMeshSweptVolume op = Swept(box, poses, tolerance);
                Assert.True(Volume(op.Result) < before && op.HullCount > hulls);
                before = Volume(op.Result);
                hulls = op.HullCount;
            }
        }

        // ---------- cover and excess ----------

        [Fact]
        public void ToolThatIsNotConvex_IsCoveredWithinTheReportedBounds()
        {
            DMesh3 tool = Ell();
            Frame3d[] poses = Winding();
            ExactMeshSweptVolume op = Swept(tool, poses, 0.02);
            Assert.Equal(2, op.SegmentCount);
            Assert.InRange(DeepestMiss(tool, poses, op.Result, op.LargestStepCount), 0, op.MaxRoundingDrift + 1e-12);
            Assert.InRange(LargestExcess(tool, poses, op.Result), 0, op.MaxExcess);
        }

        [Fact]
        public void FrontPiecesAlone_GiveTheSameSolidAsAllPieces()
        {
            DMesh3 tool = Ell();
            Frame3d[] poses = Winding();
            ExactMeshSweptVolume front = Swept(tool, poses, 0.05);
            var all = new ExactMeshSweptVolume(tool, poses) { Tolerance = 0.05, KeepAllPiecesForTests = true };
            Assert.True(all.Compute(), all.Error);
            Assert.True(front.HullCount < all.HullCount);
            Assert.InRange(DeepestMiss(tool, poses, front.Result, front.LargestStepCount, 200), 0, front.MaxRoundingDrift + 1e-12);
            Assert.InRange(Math.Abs(Volume(all.Result) / Volume(front.Result) - 1), 0, 5e-3);
        }

        [Fact]
        public void Hollow_StaysWhereTheToolNeverIs()
        {
            DMesh3 tool = Box(1, -0.5, 0, 2, 0.5, 1), hollow = Box(1.2, -0.3, 0.2, 1.8, 0.3, 0.8);
            hollow.ReverseOrientation();
            MeshEditor.Append(tool, hollow);
            ExactMeshSweptVolume op = Swept(tool, AboutZ(0.3, 0, 1));
            var judge = new Judge(op.Result);
            var middle = new Vector3d(1.5 * Math.Cos(0.15), 1.5 * Math.Sin(0.15), 0.5);
            Assert.False(judge.Inside(middle));
            Assert.InRange(judge.Distance(middle), 0.02, 0.3);
            Assert.True(judge.Inside(new Vector3d(middle.x, middle.y, 0.1)));
        }

        // the judge above can see what it is for: without the tangent points the hulls lack the outer side of the arcs
        [Fact]
        public void HullsWithoutTangentPoints_AreFound()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            Frame3d[] poses = AboutZ(Math.PI / 2, 0, 1);
            var op = new ExactMeshSweptVolume(box, poses) { Tolerance = 0.05, HullPointsForTests = (p, k, n) => p.Where((_, i) => i == p.Length - 1 || i % 3 != 2).ToArray() };
            Assert.True(op.Compute(), op.Error);
            Assert.InRange(DeepestMiss(box, poses, op.Result, op.LargestStepCount), 1e-4, 0.05);
        }

        [Fact]
        public void LostStep_IsRefusedByTheCheckOfTheCorners()
        {
            var op = new ExactMeshSweptVolume(Box(1, -0.5, 0, 2, 0.5, 1), AboutZ(Math.PI / 2, 0, 1)) { Tolerance = 0.05, HullPointsForTests = (p, k, n) => k == n - 1 ? p.Select(x => p[0]).ToArray() : p };
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.Failed, op.Status);
            Assert.Null(op.Result);
            Assert.Contains("corner of the moving tool", op.Error);
            Assert.Equal(2, op.Attempts);

            // a hull that fails for another reason than having no volume is not left out in silence
            op.HullPointsForTests = (p, k, n) => k == n - 1 ? new Vector3d[0] : p;
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.Failed, op.Status);
            Assert.Contains("hull could not be built", op.Error);
        }

        // ---------- the bound on one step ----------

        static Vector3d RandomPoint(Random r, double size) => size * new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);

        // Small tetrahedra on random screw motions, near the axis and beside it: random points of a step's hull against the tetrahedron at the best time of the whole motion. The bound
        // must hold for each, and must not be far above the largest.
        [Theory]
        [InlineData(0.3, 0.0)]
        [InlineData(0.3, 0.5)]
        [InlineData(3.0, 0.0)]
        [InlineData(3.0, 2.0)]
        [InlineData(0.0, 0.0)]
        [InlineData(3.0, 9.0)]
        public void ExcessBound_HoldsForHullsOfOneStep(double fromAxis, double travel)
        {
            var random = new Random(99);
            double closest = 0;
            for (int round = 0; round < 40; ++round) {
                Vector3d middle = new Vector3d(fromAxis, 0, 0);
                // (needles along, across and in any direction)
                Vector3d stretch = round % 3 == 0 ? new Vector3d(0.01, 1, 0.01) : round % 3 == 1 ? new Vector3d(1, 0.01, 0.01) : Vector3d.One;
                Vector3d[] corners = Enumerable.Range(0, 4).Select(_ => middle + RandomPoint(random, 0.5) * stretch).ToArray();
                var tool = new DMesh3(false, false, false);
                foreach (Vector3d c in corners) tool.AppendVertex(c);
                bool turned = (corners[1] - corners[0]).Cross(corners[2] - corners[0]).Dot(corners[3] - corners[0]) > 0;
                foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 3, 1), new Index3i(1, 3, 2), new Index3i(2, 3, 0) })
                    tool.AppendTriangle(turned ? new Index3i(t.a, t.c, t.b) : t);
                var judge = new Judge(tool);

                double angle = 0.5 + random.NextDouble();
                int n = 1 + round % 2;
                Frame3d from = new Frame3d(Vector3d.Zero, Quaterniond.Identity), to = new Frame3d(new Vector3d(0, 0, travel), Turn(Vector3d.AxisZ, angle));
                Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(from.Rotation, from.Origin, to.Rotation, to.Origin, out ExactMeshSweptVolume.ScrewMotion motion));
                motion.Measure(corners, out double length, out double radius);
                double bound = motion.ExcessBound(length, radius, n), most = 0;

                motion.Pose(0, n, out Quaterniond q0, out Vector3d o0);
                motion.Pose(1, n, out Quaterniond q1, out Vector3d o1);
                var points = new List<Vector3d>();
                foreach (Vector3d c in corners) {
                    Vector3d p0 = q0 * c + o0, p1 = q1 * c + o1;
                    points.Add(p0);
                    points.Add(p1);
                    int more = motion.TangentPoints(p0, p1, n, 0, out Vector3d low, out Vector3d high);
                    if (more > 0) points.Add(low);
                    if (more > 1) points.Add(high);
                }
                // the points themselves and the middles between two of them: the farthest from the way
                var tested = new List<Vector3d>(points);
                for (int i = 0; i < points.Count; ++i)
                    for (int j = 0; j < i; ++j)
                        tested.Add(0.5 * (points[i] + points[j]));
                foreach (Vector3d p in tested) {
                    Func<double, double> distance = t => {
                        Vector3d back = Moved(from, to, t, true)(p);
                        return judge.Inside(back) ? 0 : judge.Distance(back);
                    };
                    double[] d = Enumerable.Range(0, 41).Select(k => distance(k / 40.0)).ToArray();
                    int at = Array.IndexOf(d, d.Min());
                    double a = Math.Max(0, (at - 1) / 40.0), b = Math.Min(1, (at + 1) / 40.0), best = d.Min();
                    for (int q = 0; q < 30 && best > 0; ++q) {
                        double u = a + 0.382 * (b - a), v = a + 0.618 * (b - a), du = distance(u), dv = distance(v);
                        best = Math.Min(best, Math.Min(du, dv));
                        if (du < dv) b = v;
                        else a = u;
                    }
                    most = Math.Max(most, best);
                }
                Assert.InRange(most, 0, bound);
                closest = Math.Max(closest, most / bound);
            }
            Assert.InRange(closest, 0.5, 1);
        }

        [Fact]
        public void PieceAlongItsWayFarFromTheAxis_NeedsNoFineSteps()
        {
            Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, 0.5), Vector3d.Zero, out ExactMeshSweptVolume.ScrewMotion motion));
            // two ends of a needle that points away from the axis: seen along the axis its displacement differs along the way only
            motion.Measure(new[] { new Vector3d(9.5, 0, 0), new Vector3d(10.5, 0, 0) }, out double length, out double radius);
            Assert.InRange(length, 0, 0.1);
            Assert.Equal(10.5, radius, 12);
            motion.Measure(new[] { new Vector3d(10, -0.5, 0), new Vector3d(10, 0.5, 0) }, out length, out radius);
            Assert.InRange(length, 0.99, 1);
            // with travel along the axis the way is no longer across the needle: what is left is its share of the travel
            Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, 0.5), new Vector3d(0, 0, 4), out ExactMeshSweptVolume.ScrewMotion screw));
            screw.Measure(new[] { new Vector3d(9.5, 0, 0), new Vector3d(10.5, 0, 0) }, out length, out radius);
            double pitch = 2 / Math.Sin(0.25);
            Assert.InRange(length, pitch / Math.Sqrt(pitch * pitch + 9.5 * 9.5), pitch / Math.Sqrt(pitch * pitch + 9.5 * 9.5) + 0.06);
            // a square is seen under an angle: the ways of its corners differ in direction
            motion.Measure(new[] { new Vector3d(9, -1, 0), new Vector3d(11, -1, 0), new Vector3d(9, 1, 0), new Vector3d(11, 1, 0) }, out length, out radius);
            Assert.InRange(length, 2.2, 2.5);
            // through the axis nothing may be saved
            motion.Measure(new[] { new Vector3d(-0.5, 0, 0), new Vector3d(0.5, 0, 0) }, out length, out radius);
            Assert.Equal(1, length, 12);
        }

        // the number of steps is the smallest that keeps the tolerance, and MaxExcess is its bound with the overlap and the drift
        [Fact]
        public void Steps_AreTheFewestThatKeepTheTolerance()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, 1), Vector3d.Zero, out ExactMeshSweptVolume.ScrewMotion motion));
            motion.Measure(box.Vertices().ToArray(), out double length, out double radius);
            foreach (double tolerance in new[] { 0.1, 0.03 }) {
                ExactMeshSweptVolume op = Swept(box, AboutZ(1, 0, 1), tolerance);
                double most = tolerance * Math.Sqrt(3), overlap = most / 32;
                double excess = motion.ExcessBound(length, radius, op.LargestStepCount) + overlap;
                Assert.InRange(excess, 0, most);
                Assert.True(motion.ExcessBound(length, radius, op.LargestStepCount - 1) + overlap > most);
                Assert.Equal(excess + op.MaxRoundingDrift, op.MaxExcess, 9);
            }
        }

        [Fact]
        public void Drift_IsNoLessThanThatOfAnyUnion()
        {
            var unions = new List<ExactMeshBoolean>();
            var op = new ExactMeshSweptVolume(Ell(), Winding()) { Tolerance = 0.03, BooleanCreatedHook = b => { lock (unions) unions.Add(b); } };
            Assert.True(op.Compute(), op.Error);
            double scale = Math.Pow(2, op.WorkExponent), most = unions.Max(b => b.Rounding == null ? 0 : b.Rounding.MaxDrift);
            Assert.True(most > 1e-15, "no union moved anything: the test needs another tool");
            Assert.InRange(op.MaxRoundingDrift, 0.999 * scale * most, 1);
        }

        [Fact]
        public void LostSolidParts_AreRefused_FilledHollowsCount()
        {
            Func<double, MeshRoundingRepair.RemovalReasons, MeshRoundingRepair> removed = (volume, reason) => {
                var repair = new MeshRoundingRepair(new DMesh3());
                repair.RemovedComponentInfos.Add(new MeshRoundingRepair.RemovedComponentInfo { Resolvable = true, Volume = volume, Reason = reason, Bounds = new AxisAlignedBox3d(0, 0, 0, 1, 2, 0.5) });
                return repair;
            };
            double drift = 0.01;
            Assert.False(ExactMeshSweptVolume.only_hollows(removed(0.1, MeshRoundingRepair.RemovalReasons.VolumeChanged), ref drift));
            Assert.False(ExactMeshSweptVolume.only_hollows(removed(-0.1, MeshRoundingRepair.RemovalReasons.NotMeasured), ref drift));
            Assert.Equal(0.01, drift);
            // no point of a hollow is farther from its walls than half its thinnest side, or the radius of a ball of its volume
            Assert.True(ExactMeshSweptVolume.only_hollows(removed(-0.9, MeshRoundingRepair.RemovalReasons.VolumeChanged), ref drift));
            Assert.Equal(0.25, drift, 12);
            drift = 0;
            Assert.True(ExactMeshSweptVolume.only_hollows(removed(-4 * Math.PI / 3 * 1e-3, MeshRoundingRepair.RemovalReasons.VolumeChanged), ref drift));
            Assert.Equal(0.1, drift, 12);

            var op = new ExactMeshSweptVolume(RoughBall(5, 7), AboutZ(0.3, 0, 1)) { Tolerance = 0.05, LosePartsForTests = 1 };
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.Failed, op.Status);
            Assert.Null(op.Result);
            Assert.Contains("lost", op.Error);
        }

        // without it, equal walls of neighbouring steps leave cracks as thin as paper on real tools
        [Fact]
        public void EveryHull_ReachesBackIntoTheStepBefore()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            int seen = 0;
            var op = new ExactMeshSweptVolume(box, AboutZ(1, 0, 1)) { Tolerance = 0.05, HullPointsForTests = (p, k, n) => {
                Vector3d middle = Vector3d.Zero, last = p[p.Length - 1];
                for (int i = 0; i + 1 < p.Length; i += 3) middle += p[i] / 8;
                double b = 1.0 / n;
                Vector3d way = Turn(Vector3d.AxisZ, -b) * middle - middle, off = last - middle;
                Assert.Equal(25, p.Length);
                Assert.InRange(off.Length, 1e-6, 0.0321 * way.Length);
                Assert.InRange(off.Dot(way) / (off.Length * way.Length), 1 - 1e-6, 1 + 1e-6);
                Interlocked.Increment(ref seen);
                return p;
            } };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(op.HullCount, seen);
        }

        // ---------- the inside of a thick tool ----------

        // the pieces cover the skin only: the inside comes from the tool at its start, or from what passes over it
        [Fact]
        public void ThickTool_KeepsItsInside()
        {
            DMesh3 tool = RoughBall(8, 12);
            var inTool = new Judge(tool);
            foreach (double angle in new[] { 0.1, 0.6 }) {
                Frame3d[] poses = AboutZ(angle, 0.1, 1);
                {
                    var moved = new DMesh3(tool);
                    foreach (int v in moved.VertexIndices()) moved.SetVertex(v, tool.GetVertex(v) + new Vector3d(2, 0, 0));
                    ExactMeshSweptVolume op = Swept(moved, poses, 0.02);
                    var judge = new Judge(op.Result);
                    var random = new Random(5);
                    int inside = 0;
                    double deepest = 0;
                    for (int i = 0; i < 600; ++i) {
                        Vector3d p = RandomPoint(random, 1);
                        if (!inTool.Inside(p))
                            continue;
                        inside++;
                        double time = i % 3 == 0 ? 0 : i % 3 == 1 ? 1 : random.NextDouble();
                        Vector3d x = Moved(poses[0], poses[1], time, false)(p + new Vector3d(2, 0, 0));
                        if (!judge.Inside(x))
                            deepest = Math.Max(deepest, judge.Distance(x));
                    }
                    Assert.True(inside > 200);
                    Assert.InRange(deepest, 0, op.MaxRoundingDrift + 1e-12);
                }
            }
        }

        // ---------- the drift is a bound ----------

        // two nearly equal bodies in one mesh: the union that makes one tool of them rounds and repairs, before the sweep and in a straight sweep
        static DMesh3 NearCopies(double e)
        {
            DMesh3 a = RoughBall(8, 12, 0.06, 0.5, 19), b = new DMesh3(a);
            Quaterniond q = Turn(new Vector3d(1, 2, 3), e);
            foreach (int v in b.VertexIndices()) b.SetVertex(v, q * a.GetVertex(v) + new Vector3d(e, -e, 0.3 * e));
            MeshEditor.Append(a, b);
            return a;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ToolOfNearCopies_SticksOutByNoMoreThanTheDrift(bool turns)
        {
            double worst = 0;
            foreach (double e in new[] { 0.9e-6, 1.1e-6, 1.3e-6, 1.7e-6 }) {
                DMesh3 tool = NearCopies(e);
                var to = new Vector3d(0.3, 0.2, 0.1);
                Frame3d[] poses = { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(to, turns ? Turn(new Vector3d(1, -1, 3), 0.3) : Quaterniond.Identity) };
                var unions = new List<ExactMeshBoolean>();
                var op = new ExactMeshSweptVolume(tool, poses) { Tolerance = 0.05, BooleanCreatedHook = b => { lock (unions) unions.Add(b); } };
                Assert.True(op.Compute(), op.Error);
                var judge = new Judge(op.Result);
                double deepest = 0;
                foreach (Vector3d p in tool.Vertices())
                    foreach (double t in new[] { 0.0, 1 }) {
                        Vector3d x = poses[(int)t].FromFrameP(p);
                        if (!judge.Inside(x))
                            deepest = Math.Max(deepest, judge.Distance(x));
                    }
                Assert.InRange(deepest, 0, op.MaxRoundingDrift + 1e-14);
                Assert.True(op.MaxExcess >= op.MaxRoundingDrift);
                // the union that makes one body of the tool (the second one, in a frame of its own) comes on top of what the largest later one moved
                double toolScale = Math.Pow(2, Math.Round(Math.Log(tool.CachedBounds.DiagonalLength / unions[1].Result.CachedBounds.DiagonalLength, 2)));
                double prepared = toolScale * unions[1].Rounding.MaxDrift, later = unions.Skip(2).Max(b => b.Rounding == null ? 0 : b.Rounding.MaxDrift);
                Assert.True(prepared > 1e-7);
                Assert.InRange(op.MaxRoundingDrift, 0.999 * (prepared + Math.Pow(2, op.WorkExponent) * later), 1e-4);
                worst = Math.Max(worst, deepest);
                output.WriteLine($"{turns} {e}: deepest {deepest:E2} drift {op.MaxRoundingDrift:E2}");
            }
            Assert.True(worst > 1e-8, "the tools show nothing: " + worst);
        }

        // many short straight pieces: chunks and their merges
        [Fact]
        public void ChunksOfAStraightSweep_CountTheirDrift()
        {
            int leftMore = 0, rightMore = 0;
            foreach (double e in new[] { 1.1e-6, 5e-6 })
                foreach (int batch in new[] { 2, 3 })
                    foreach (bool reversed in new[] { false, true }) {
                        Vector3d[] way = Enumerable.Range(0, 7).Select(i => new Vector3d(0.2 * i, 0.05 * i * i, 0.01 * i)).ToArray();
                        if (reversed) Array.Reverse(way);
                        var unions = new List<ExactMeshBoolean>();
                        var op = new ExactMeshSweptVolume(NearCopies(e), way) { BatchSegments = batch, BooleanCreatedHook = unions.Add };
                        Assert.True(op.Compute(), op.Error);
                        Assert.True(op.UsedBatchedTree);
                        // the check of the tool, its union, the chunks (three of two pieces, or two of three), the merges: the first two chunks, then the third
                        Assert.Equal(batch == 2 ? 7 : 5, unions.Count);
                        double scale = Math.Pow(2, op.WorkExponent);
                        Func<int, double> moved = i => unions[i].Rounding == null ? 0 : scale * unions[i].Rounding.MaxDrift;
                        double left = batch == 2 ? Math.Max(moved(2), moved(3)) + moved(5) : moved(2), right = batch == 2 ? moved(4) : moved(3);
                        double least = moved(1) + Math.Max(left, right) + moved(unions.Count - 1);
                        output.WriteLine($"chunks {e} {batch} {reversed}: left {left:E1} right {right:E1} sum {least:E1}");
                        Assert.True(moved(1) > 0);
                        Assert.InRange(op.MaxRoundingDrift, 0.999 * least, least + 1e-13);
                        if (left > 1.1 * right) leftMore++;
                        if (right > 1.1 * left) rightMore++;
                    }
            Assert.True(leftMore > 0 && rightMore > 0, "one side always moved more: the test cannot tell them apart");
        }

        // far from the origin the way back to the caller's coordinates rounds, and what that breaks is repaired
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void FarFromTheOrigin_TheLastRoundingCounts(bool turns)
        {
            int repaired = 0;
            for (int i = 1; i < 9; ++i) {
                // (a tiny body beside the tool: its corners are some last digits apart)
                DMesh3 tool = RoughBall(4, 5), tiny = RoughBall(5, 7, 0.3, 2e-4 * (1 + i % 5), i);
                foreach (int v in tiny.VertexIndices()) tiny.SetVertex(v, tiny.GetVertex(v) + new Vector3d(1.5, 0, 0));
                MeshEditor.Append(tool, tiny);
                var far = new Vector3d(3e10 + 1000 * i, 5e10, 7e10);
                double angle = i % 2 == 0 ? 0.4 : 0.05;
                Quaterniond q = Turn(new Vector3d(1, 2, 3 + i), angle);
                Frame3d[] poses = { new Frame3d(far, Quaterniond.Identity), new Frame3d(far + new Vector3d(1, 0.5, 0.25), q) };
                var op = turns ? new ExactMeshSweptVolume(tool, poses) { Tolerance = 0.03 } : new ExactMeshSweptVolume(tool, poses.Select(f => f.Origin).ToArray());
                if (!op.Compute()) {
                    output.WriteLine(op.Error);
                    continue;
                }
                output.WriteLine($"far {i} {angle}: drift {op.MaxRoundingDrift:E2} last {op.worldRepairDrift:E2}");
                double digit = Math.Pow(2, -16);         // of 7e10
                Assert.InRange(op.MaxRoundingDrift, 4 * digit + op.worldRepairDrift, 1e-3);
                if (op.worldRepairDrift > 0) repaired++;
                if (!turns) {
                    // so large that the last repair works on a scaled copy: its drift is scaled back
                    double large = Math.Pow(2, 120);
                    foreach (int v in tool.VertexIndices()) tool.SetVertex(v, large * tool.GetVertex(v));
                    var scaled = new ExactMeshSweptVolume(tool, poses.Select(f => large * f.Origin).ToArray());
                    Assert.True(scaled.Compute(), scaled.Error);
                    Assert.Equal(large * op.MaxRoundingDrift, scaled.MaxRoundingDrift);
                }
            }
            Assert.True(repaired > 0, "no sweep needed the last repair");
        }

        // ---------- front pieces, one face at a time ----------

        [Fact]
        public void FaceThatMovesOutwardsAtOneCorner_OrSlowly_IsKept()
        {
            // a turn about z through the origin with travel: a face with the normal (0, 1, 0) moves outwards where x > 0, one with (0, 0, 1) by the travel alone
            Func<double, Vector3d, Vector3d, Vector3d, Vector3d, int> kept = (travel, normal, a, b, c) => {
                Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, 1), new Vector3d(0, 0, travel), out ExactMeshSweptVolume.ScrewMotion motion));
                var piece = new ExactMeshMinkowskiSum.SurfacePiece { Corners = new[] { a, b, c } };
                piece.Faces.Add(new ExactMeshMinkowskiSum.SurfaceFace { Corners = piece.Corners, Normal = normal });
                return new ExactMeshSweptVolume().front_pieces(new List<ExactMeshMinkowskiSum.SurfacePiece> { piece }, motion, out double fastest).Count;
            };
            Vector3d low = new Vector3d(-1, 0, 0), top = new Vector3d(-1, 0, 1), end = new Vector3d(0.25, 0, 0);
            Assert.Equal(1, kept(0, Vector3d.AxisY, end, top, low));
            Assert.Equal(1, kept(0, Vector3d.AxisY, low, end, top));
            Assert.Equal(1, kept(0, Vector3d.AxisY, top, low, end));
            Assert.Equal(0, kept(0, Vector3d.AxisY, top, low, new Vector3d(-0.25, 0, 0)));
            Assert.Equal(0, kept(0, -Vector3d.AxisY, end, 2 * end, end + Vector3d.AxisZ));
            Vector3d x = new Vector3d(1, 0, 0), y = new Vector3d(0, 1, 0);
            Assert.Equal(1, kept(1e-9, Vector3d.AxisZ, Vector3d.Zero, x, y));
            Assert.Equal(0, kept(-1e-9, Vector3d.AxisZ, Vector3d.Zero, x, y));
            Assert.Equal(0, kept(0, Vector3d.AxisZ, Vector3d.Zero, x, y));
        }

        // ---------- the written formulas ----------

        [Fact]
        public void BoundAndLength_AreTheWrittenFormulas()
        {
            foreach (double travel in new[] { 0, 0.7, -5 })
                foreach (double angle in new[] { 0.2, 1.5 }) {
                    Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, angle), new Vector3d(0, 0, travel), out ExactMeshSweptVolume.ScrewMotion motion));
                    foreach (int n in new[] { 1, 3 }) {
                        double b = angle / (2 * n), length = 0.6, radius = 2.5, d = Math.Abs(travel) / (2 * n) * (Math.Tan(b) / b - 1);
                        double e = 0.5 * Math.Sin(b) * length + radius * (1 / Math.Cos(b) - 1) + radius * (1 - Math.Cos(b)) + 0.065 * radius * b * b * b + d;
                        Assert.InRange(motion.ExcessBound(length, radius, n) / e, 1 - 1e-12, 1 + 1e-12);
                    }
                    // two corners at the distance 1 from their middle: the rule for pieces beside the axis starts where the nearest place is farther than their distance 2
                    foreach (double at in new[] { 2.9, 3.1, 12 }) {
                        motion.Measure(new[] { new Vector3d(at - 1, 0, 0), new Vector3d(at + 1, 0, 0) }, out double length, out double radius);
                        Assert.Equal(at + 1, radius, 12);
                        double g = Math.Abs(travel) / (2 * Math.Sin(angle / 2)), r0 = at - 1, q = g / Math.Sqrt(g * g + r0 * r0), f = Math.Asin(1 / at);
                        double known = r0 > 2 ? Math.Min(2, 2 * q + 2 * Math.Sin(f / 2) * 2) : 2;
                        Assert.Equal(known, length, 12);
                    }
                }
            Assert.True(ExactMeshSweptVolume.ScrewMotion.Between(Quaterniond.Identity, Vector3d.Zero, Turn(Vector3d.AxisZ, 1.6), Vector3d.Zero, out ExactMeshSweptVolume.ScrewMotion wide));
            Assert.Equal(2, wide.LeastSteps);
        }

        // ---------- what the unions are told, and what comes back ----------

        [Fact]
        public void Unions_AreNotStrict_AndTrustOnlyCleanSolids()
        {
            foreach (bool safe in new[] { true, false }) {
                var unions = new List<ExactMeshBoolean>();
                var op = new ExactMeshSweptVolume(RoughBall(5, 7), AboutZ(0.3, 0.5, 1)) { Tolerance = 0.05, SafeRounding = safe, BooleanCreatedHook = b => { lock (unions) unions.Add(b); } };
                Assert.True(op.Compute(), op.Error);
                List<ExactMeshBoolean> united = unions.Where(b => b.CertifiedInputs != null).ToList();
                Assert.All(united, b => Assert.False(b.StrictRounding));
                // the tool at its start has had no check
                Assert.Contains(united, b => b.CertifiedInputs.Contains(false));
                if (!safe) {
                    // without the repair no union is known to be clean: only the hulls are
                    Assert.Contains(united, b => b.CertifiedInputs.Length > 1 && b.CertifiedInputs.All(c => !c));
                }
            }
        }

        [Fact]
        public void UnionOverItsBudget_NamesTheBudget()
        {
            var op = new ExactMeshSweptVolume(RoughBall(5, 7), AboutZ(0.5, 0, 1)) { Tolerance = 0.02, MaxPieces = 1500 };
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.BudgetExceeded, op.Status);
            Assert.Null(op.Result);
        }

        [Fact]
        public void HullsThatAreALittleShort_AreRefused()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            var op = new ExactMeshSweptVolume(box, AboutZ(1, 0, 1)) { Tolerance = 0.05, HullPointsForTests = (p, k, n) => {
                Vector3d middle = Vector3d.Zero;
                foreach (Vector3d x in p) middle += x / p.Length;
                return p.Select(x => middle + (1 - 1e-3) * (x - middle)).ToArray();
            } };
            Assert.False(op.Compute());
            Assert.Contains("corner of the moving tool", op.Error);
        }

        // a turn too small to see twists the walls by a last digit: the first try fails in the clean-up, the second with one step more does not
        [Fact]
        public void SecondTry_HelpsWhereTheFirstFails()
        {
            int helped = 0;
            foreach (double angle in new[] { 1e-12, 3e-12, 1e-11 }) {
                var op = new ExactMeshSweptVolume(Box(0, 0, 0, 1, 1, 1), new[] { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(new Vector3d(1, 2, 3), Turn(new Vector3d(1, 1, 0), angle)) });
                Assert.True(op.Compute(), op.Error);
                output.WriteLine($"second try {angle}: {op.Attempts}");
                helped += op.Attempts == 2 ? 1 : 0;
            }
            Assert.True(helped > 0, "no first try failed: the test needs another way");
        }

        // ---------- no surface is lost (the joining of pieces has a limit elsewhere) ----------

        // a ball with a relief: hardly any faces join
        static DMesh3 RoughBall(int rings, int around, double relief = 0.05, double radius = 1, int seed = 17)
        {
            var m = new DMesh3(false, false, false);
            var random = new Random(seed);
            int south = m.AppendVertex(new Vector3d(0, 0, -radius)), north = m.AppendVertex(new Vector3d(0, 0, radius));
            for (int i = 1; i < rings; ++i)
                for (int j = 0; j < around; ++j) {
                    double a = Math.PI * i / rings, b = 2 * Math.PI * j / around, r = radius * (1 - relief * random.NextDouble());
                    m.AppendVertex(new Vector3d(r * Math.Sin(a) * Math.Cos(b), r * Math.Sin(a) * Math.Sin(b), -r * Math.Cos(a)));
                }
            for (int j = 0; j < around; ++j) {
                int k = (j + 1) % around, last = 2 + (rings - 2) * around;
                m.AppendTriangle(south, 2 + k, 2 + j);
                m.AppendTriangle(north, last + j, last + k);
                for (int i = 0; i + 2 < rings; ++i) {
                    int p = 2 + i * around;
                    m.AppendTriangle(p + j, p + k, p + around + k);
                    m.AppendTriangle(p + j, p + around + k, p + around + j);
                }
            }
            return m;
        }

        [Fact]
        public void MoreThan6000Pieces_KeepAllOfTheSurface()
        {
            DMesh3 ball = RoughBall(90, 130);
            List<ExactMeshMinkowskiSum.SurfacePiece> pieces = ExactMeshMinkowskiSum.ConvexSurfacePieces(ball, CancellationToken.None);
            Assert.NotNull(pieces);
            Assert.True(pieces.Count > 6000, pieces.Count + " pieces");
            double area = 0;
            foreach (ExactMeshMinkowskiSum.SurfacePiece piece in pieces) {
                var corners = new HashSet<Vector3d>(piece.Corners);
                foreach (ExactMeshMinkowskiSum.SurfaceFace face in piece.Faces) {
                    Assert.All(face.Corners, c => Assert.Contains(c, corners));
                    for (int i = 1; i + 1 < face.Corners.Length; ++i)
                        area += 0.5 * (face.Corners[i] - face.Corners[0]).Cross(face.Corners[i + 1] - face.Corners[0]).Dot(face.Normal);
                }
            }
            Assert.Equal(MeshMeasurements.VolumeArea(ball, ball.TriangleIndices(), ball.GetVertex).y, area, 9);
        }

        [Fact]
        public void TriangleThatIsInNoPatch_IsNoticed()
        {
            var one = System.Numerics.BigInteger.One;
            var operand = new ExactMeshMinkowskiSum.OperandData {
                LocalVertices = new[] { new ConvexHull3.ExactInt3(0, 0, 0), new ConvexHull3.ExactInt3(one, 0, 0), new ConvexHull3.ExactInt3(0, one, 0), new ConvexHull3.ExactInt3(2, 0, 0) },
                Triangles = new[] { new Index3i(0, 1, 2), new Index3i(1, 3, 2), new Index3i(0, 1, 3) }           // (the last has no area)
            };
            Assert.True(ExactMeshMinkowskiSum.holds_all_with_area(operand, new List<Index3i> { operand.Triangles[0], operand.Triangles[1] }));
            Assert.False(ExactMeshMinkowskiSum.holds_all_with_area(operand, new List<Index3i> { operand.Triangles[0] }));
        }

        [Fact]
        public void PiecesCutOffByALimit_AreRefused()
        {
            DMesh3 tool = RoughBall(6, 8);
            Frame3d[] poses = AboutZ(0.2, 0.5, 1);
            try {
                ExactMeshMinkowskiSum.SurfacePieceLimitForTests = 10;
                Assert.Null(ExactMeshMinkowskiSum.ConvexSurfacePieces(tool, CancellationToken.None));
                var op = new ExactMeshSweptVolume(tool, poses);
                Assert.False(op.Compute());
                Assert.Equal(SweepStatus.Failed, op.Status);
                Assert.Null(op.Result);
            } finally {
                ExactMeshMinkowskiSum.SurfacePieceLimitForTests = 0;
            }
            Swept(tool, poses, 0.05);
        }

        // ---------- frames, reuse, determinism ----------

        static void AssertSame(DMesh3 expected, DMesh3 actual, double scale = 1)
        {
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            Assert.Equal(expected.Vertices().Select(v => scale * v), actual.Vertices());
            Assert.Equal(expected.Triangles(), actual.Triangles());
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All().Select(s => new object[] { s });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Result_IsTheSameInEveryFrame(Similarity s)
        {
            // the tool moved with its poses: a point v of the tool becomes s(v), so the pose P becomes s P s^-1
            DMesh3 tool = Ell();
            Frame3d[] poses = { new Frame3d(new Vector3d(0.25, 0, 0), Quaterniond.Identity), new Frame3d(new Vector3d(0.75, 0.5, 0.125), Turn(new Vector3d(-0.5, 1, 2), 0.7)) };
            ExactMeshSweptVolume plain = Swept(tool, poses, 0.05);

            var moved = new DMesh3(tool);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, s.Apply(tool.GetVertex(v)));
            // the tool stays near the origin and the poses carry the frame, as a user would set it: s(P(v)) = (R Q)(scaled v) + s(origin)
            var scaled = new DMesh3(tool);
            foreach (int v in scaled.VertexIndices())
                scaled.SetVertex(v, s.Scale * tool.GetVertex(v));
            Quaterniond r = s.Rotation.EpsilonEqual(Matrix3d.Identity, 0) ? Quaterniond.Identity : new Quaterniond(s.Rotation);
            Frame3d[] turned = poses.Select(p => new Frame3d(s.Apply(p.Origin), r * p.Rotation)).ToArray();
            ExactMeshSweptVolume other = Swept(scaled, turned, 0.05);

            Assert.Equal(plain.LargestStepCount, other.LargestStepCount);
            if (s.IsExact) {
                AssertSame(plain.Result, other.Result, s.Scale);
                Assert.Equal(s.Scale * plain.MaxExcess, other.MaxExcess);
                Assert.Equal(s.Scale * plain.MaxRoundingDrift, other.MaxRoundingDrift);
                return;
            }
            var back = new DMesh3(other.Result);
            foreach (int v in back.VertexIndices())
                back.SetVertex(v, s.Inverse(back.GetVertex(v)));
            Assert.InRange(Math.Abs(Volume(back) / Volume(plain.Result) - 1), 0, 1e-5);
            Assert.InRange(DeepestMiss(tool, poses, back, other.LargestStepCount, 150), 0, (other.MaxRoundingDrift + 8 * s.Resolution(3) * s.Scale) / s.Scale + 1e-12);

            // and a tool that lies far away itself, for a pose that turns it on the spot
            if (s.Translation != Vector3d.Zero) {
                Vector3d c = s.Apply(new Vector3d(0.5, 0.5, 0.25));
                Quaterniond q = Turn(new Vector3d(1, 2, 3), 0.5);
                ExactMeshSweptVolume far = Swept(moved, new[] { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(c - q * c, q) }, 0.05);
                Assert.InRange((far.Result.CachedBounds.Center - c).Length, 0, 0.2 * s.Scale);
            }
        }

        [Fact]
        public void TooFarForTheTolerance_IsRefused()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            Frame3d[] poses = { new Frame3d(new Vector3d(1e12, 0, 0), Quaterniond.Identity), new Frame3d(new Vector3d(1e12, 1, 0), Turn(Vector3d.AxisZ, 0.5)) };
            var op = new ExactMeshSweptVolume(box, poses);
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.InvalidInput, op.Status);
        }

        [Fact]
        public void Reuse_GivesTheSameAsAFreshInstance()
        {
            DMesh3 tool = Ell();
            Frame3d[] poses = Winding();
            Vector3d[] way = { Vector3d.Zero, new Vector3d(1, 0.5, 0.25) };
            var op = new ExactMeshSweptVolume(tool, poses) { Tolerance = 0.05, Waypoints = way };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = op.Result;
            double excess = op.MaxExcess;
            Assert.Same(tool, op.Tool);
            Assert.Same(way, op.Waypoints);

            op.Poses = null;
            Assert.True(op.Compute(), op.Error);
            Assert.InRange(op.MaxExcess, 1e-17, 1e-13);
            Assert.Equal(op.MaxExcess, op.MaxRoundingDrift);
            Assert.Equal(0, op.HullCount);
            var fresh = new ExactMeshSweptVolume(tool, way);
            Assert.True(fresh.Compute());
            AssertSame(fresh.Result, op.Result);

            op.Poses = AboutZ(Math.PI, 0, 1);
            Assert.False(op.Compute());
            Assert.Null(op.Result);

            op.Poses = poses;
            Assert.True(op.Compute(), op.Error);
            AssertSame(first, op.Result);
            Assert.Equal(excess, op.MaxExcess);
        }

        [Fact]
        public void ParallelAndSerial_GiveTheSameResult()
        {
            DMesh3 tool = Ell();
            ExactMeshSweptVolume parallel = Swept(tool, Winding(), 0.03), again = Swept(tool, Winding(), 0.03);
            AssertSame(parallel.Result, again.Result);
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                ExactMeshSweptVolume serial = Swept(tool, Winding(), 0.03);
                AssertSame(parallel.Result, serial.Result);
                Assert.Equal(parallel.MaxRoundingDrift, serial.MaxRoundingDrift);
                Assert.Equal(parallel.HullCount, serial.HullCount);
            } finally {
                gParallel.SerialOnThisThread = before;
            }
        }

        // ---------- poses without a turn ----------

        [Fact]
        public void PosesWithoutATurn_TakeTheExactWay()
        {
            DMesh3 tool = Ell();
            Vector3d[] way = { Vector3d.Zero, new Vector3d(1, 0.5, 0.25), new Vector3d(1, 2, 0) };
            var exact = new ExactMeshSweptVolume(tool, way);
            Assert.True(exact.Compute());
            var op = new ExactMeshSweptVolume(tool, way.Select(p => new Frame3d(p, Quaterniond.Identity)).ToArray());
            Assert.True(op.Compute(), op.Error);
            AssertSame(exact.Result, op.Result);
            Assert.Equal(0, op.HullCount);
            Assert.InRange(op.MaxExcess, 1e-17, 1e-13);
            Assert.Equal(exact.MaxExcess, op.MaxExcess);

            // the same turn in every pose (q and -q are one turn)
            Quaterniond q = Turn(new Vector3d(1, 2, 3), 0.8);
            var turned = new ExactMeshSweptVolume(tool, way.Select((p, i) => new Frame3d(p, i == 1 ? -q : q)).ToArray());
            Assert.True(turned.Compute(), turned.Error);
            Assert.Equal(0, turned.HullCount);
            Assert.InRange(turned.MaxExcess, 1e-17, 1e-13);
            var copy = new DMesh3(tool);
            foreach (int v in copy.VertexIndices()) copy.SetVertex(v, q * tool.GetVertex(v));
            var direct = new ExactMeshSweptVolume(copy, way);
            Assert.True(direct.Compute());
            AssertSame(direct.Result, turned.Result);
            Assert.True(turned.MaxExcess > direct.MaxExcess);            // the rounding of the turned tool
            Assert.Same(tool, turned.Tool);
            Assert.Null(turned.Waypoints);
        }

        // ---------- refusals ----------

        [Fact]
        public void UnclearOrInvalidPoses_AreRefused()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            Func<Frame3d[], ExactMeshSweptVolume> refused = poses => {
                var op = new ExactMeshSweptVolume(box, poses);
                Assert.False(op.Compute());
                Assert.Null(op.Result);
                Assert.Equal(SweepStatus.InvalidInput, op.Status);
                return op;
            };
            Assert.Contains("half turn", refused(AboutZ(Math.PI, 0, 1)).Error);
            Assert.Contains("half turn", refused(AboutZ(Math.PI - 1e-8, 1, 1)).Error);
            refused(new Frame3d[0]);
            refused(new[] { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(Vector3d.Zero, new Quaterniond(0, 0, 0, 0)) });
            refused(new[] { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(Vector3d.Zero, new Quaterniond(0, double.NaN, 0, 1)) });
            refused(new[] { new Frame3d(Vector3d.Zero, Quaterniond.Identity), new Frame3d(new Vector3d(0, double.PositiveInfinity, 0), Turn(Vector3d.AxisZ, 1)) });

            // the short way: 200 degrees are taken as -160
            ExactMeshSweptVolume back = Swept(Box(1, -0.5, 0, 2, 0.5, 1), AboutZ(Math.PI * 200 / 180, 0, 1), 0.1);
            Assert.False(new Judge(back.Result).Inside(new Vector3d(0, 1.5, 0.5)));
            Assert.True(new Judge(back.Result).Inside(new Vector3d(0, -1.5, 0.5)));
        }

        [Fact]
        public void OptionsThatDoNotFit_AreRefused()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            Frame3d[] poses = AboutZ(1, 0, 1);
            foreach (double tolerance in new[] { 0, -1, double.NaN, 1.5, 1e-7 }) {
                var op = new ExactMeshSweptVolume(box, poses) { Tolerance = tolerance };
                Assert.False(op.Compute());
                Assert.Equal(SweepStatus.InvalidParameters, op.Status);
            }
            var groups = new ExactMeshSweptVolume(box, poses) { TrackSegmentGroups = true };
            Assert.False(groups.Compute());
            Assert.Equal(SweepStatus.InvalidParameters, groups.Status);
            Assert.Null(new ExactMeshSweptVolume(box, poses).BuildExactSweepCycle(out SweepStatus status, out string error));
            Assert.Equal(SweepStatus.InvalidParameters, status);
            Assert.NotNull(error);
            Assert.Null(new ExactMeshSweptVolume(box, poses).ToExactMesh(out status, out error));
            Assert.Equal(SweepStatus.InvalidParameters, status);

            // more hulls than any union would finish: said before the work starts
            var many = new ExactMeshSweptVolume(Box(100, -0.5, 0, 101, 0.5, 1), AboutZ(3, 0, 1)) { Tolerance = 1e-6 };
            Assert.False(many.Compute());
            Assert.Equal(SweepStatus.BudgetExceeded, many.Status);
            Assert.Contains("Tolerance", many.Error);
        }

        [Fact]
        public void WithoutSafeRounding_TheSolidIsTheSame()
        {
            DMesh3 box = Box(1, -0.5, 0, 2, 0.5, 1);
            var raw = new ExactMeshSweptVolume(box, AboutZ(1, 0.5, 1)) { Tolerance = 0.05, SafeRounding = false };
            Assert.True(raw.Compute(), raw.Error);
            Assert.False(raw.RoundingClean);
            Assert.Equal(Volume(Swept(box, AboutZ(1, 0.5, 1), 0.05).Result), Volume(raw.Result), 9);
        }

        // ---------- cancel and progress ----------

        sealed class Listener : IProgress<OperationProgress>
        {
            public readonly List<OperationProgress> Seen = new List<OperationProgress>();
            public Action<OperationProgress> Do;
            public void Report(OperationProgress p)
            {
                lock (Seen)
                    Seen.Add(p);
                Do?.Invoke(p);
            }
        }

        [Fact]
        public void Progress_NamesTheStagesInOrder()
        {
            var listener = new Listener();
            var op = new ExactMeshSweptVolume(Ell(), Winding()) { Tolerance = 0.05, Progress = listener };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(new[] { "validate", "surface_pieces", "steps", "union", "finalize" }, listener.Seen.Select(p => p.Stage).Distinct());
            Assert.True(listener.Seen.Count(p => p.Stage == "union") > 5);
        }

        [Theory]
        [InlineData("validate")]
        [InlineData("surface_pieces")]
        [InlineData("steps")]
        [InlineData("union")]
        [InlineData("finalize")]
        public void Cancel_StopsInEveryStage(string stage)
        {
            using (var source = new CancellationTokenSource()) {
                var listener = new Listener();
                listener.Do = p => { if (p.Stage == stage) source.Cancel(); };
                var op = new ExactMeshSweptVolume(Ell(), Winding()) { Tolerance = 0.02, Progress = listener, Cancellation = source.Token };
                Assert.False(op.Compute());
                Assert.Equal(SweepStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
                Assert.Equal(stage, listener.Seen.Last().Stage);
            }
        }
    }
}
