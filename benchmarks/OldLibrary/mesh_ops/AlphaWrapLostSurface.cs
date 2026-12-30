using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        /// <summary>
        /// MeasureLostSurface: how much of the input's shape the wrap closed over: the share of the input's surface that one can see from outside and that Result does not follow: it is not within the offset plus LostSurfaceDepth
        /// times the diagonal of the input, or only on the far side of a wall. Eg the walls of a slot narrower than about 2 * UsedAlpha, or a corner that a large alpha rounds. 0: none of that was found; a loss that is less deep than that is not seen, nor is a space inside a single sheet that the wrap filled (eg a box
        /// without wall thickness): the sheet is there as soon as the wrap follows one of its two sides. Surface that is hidden inside the input counts on
        /// neither side of the share, and so does surface deep in a hole that is narrow for its depth (more than about 10 times), which few ways out lead to. A sampled value: good to about a tenth of itself where it is above 1 % and
        /// at least a tenth of the input's surface can be seen, rougher elsewhere. It changes neither Result nor Status. NaN if it was not measured: MeasureLostSurface is false, no Result, no triangles with an area (eg a point
        /// cloud), or a cancel (CancelF) after the wrap was finished, which ends the measure only.
        /// It does not say that the wrap failed: there is no right alpha for every purpose, closed gaps can be what is wanted, and seams between parts that touch or overlap count too. If the shape matters, set a smaller Alpha
        /// </summary>
        public double LostSurfaceShare { get; private set; } = double.NaN;
        /// <summary> MeasureLostSurface: LostSurfaceShare is above LostSurfaceMarkShare: the wrap closed over shape that one can see in the input. false also where nothing was measured </summary>
        public bool LostSurface { get { return LostSurfaceShare > LostSurfaceMarkShare; } }
        /// <summary> the share above which LostSurface is true (chosen on 292 real files, #4466) </summary>
        public const double LostSurfaceMarkShare = 0.0015;
        /// <summary> LostSurfaceShare: surface counts as lost from this depth on, beyond the offset, relative to the diagonal of the input </summary>
        public const double LostSurfaceDepth = 0.005;

        /// <summary>
        /// opt-in (default false): measure LostSurfaceShare after the wrap. For who tunes Alpha, and for code that uses a wrap as a step and has to know what it closed over. Off, it takes no time, LostSurfaceShare is NaN
        /// and LostSurface false. Result and Status are the same either way
        /// </summary>
        public bool MeasureLostSurface = false;
        [ThreadStatic] internal static int LostSurfaceMeasuresOnThisThread;     // for the tests

        // on the final Result, in the coordinates of the input
        void measure_lost_surface()
        {
            if (MeasureLostSurface == false || Result == null || Mesh == null || (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached))
                return;
            ++LostSurfaceMeasuresOnThisThread;
            phaseTimer.Restart();
            // (a fitted surface lies on the input)
            double explained = FitReport != null && FitReport.KeptPlainWrap == false ? 0 : UsedOffset;
            double diagonal = MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength;
            LostSurfaceShare = AlphaWrapLostSurface.Share(Mesh, Result, explained + LostSurfaceDepth * diagonal, team, cancelled);
            end_phase("lost_surface");
        }
    }

    /// <summary>
    /// The share of the surface of an input, of what one can see of it from outside, that a result has lost (MeshAlphaWrap.LostSurfaceShare). Points spread evenly over the area. One is there if the result comes within reach
    /// of it and the straight way between them does not pass through the input: the result on the far side of a thin wall says nothing about this side. One can be seen if a
    /// ray from it in one of a fixed set of directions leaves the input without a hit. No triangle direction and no winding number is used, so the input can be any soup. The points and directions are fixed, and the sums are
    /// of whole numbers: the same value for any number of threads, and for an input scaled by a power of two.
    /// </summary>
    internal static class AlphaWrapLostSurface
    {
        internal const int Samples = 40000, Directions = 256;
        const double GoldenRatio = 0.6180339887498949, Rounding = 1.0 / (1L << 49);     // Rounding: 8 units in the last place
        // Whether a point can be seen takes one or two rays where it can and Directions of them where it is hidden, so only some are asked: one in NearStride of those that are there, which only
        // tell how much there is to see, and about MaxFar of the lost ones
        const int NearStride = 64, MaxFar = 1000;
        const int Chunk = 1024, AskedChunk = 64;

        /// <summary> NaN if nothing can be seen or if cancelled </summary>
        internal static double Share(DMesh3 input, DMesh3 result, double reach, WorkerTeam team, Func<bool> cancel)
        {
            Vector3d[] points = spread(input);
            if (points == null || cancel())
                return double.NaN;
            // (a CancelF that is true once only is kept: a chunk that was left out would read as surface that is there)
            bool stopped = false;
            Func<bool> stop = () => {
                if (System.Threading.Volatile.Read(ref stopped) == false && cancel())
                    System.Threading.Volatile.Write(ref stopped, true);
                return System.Threading.Volatile.Read(ref stopped);
            };
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(input);
            // (far from the origin at least a few roundings of a coordinate: a point, and the result that was fitted to it, lie that far off the input)
            double step = Math.Max(1e-6 * box.DiagonalLength, Rounding * Math.Max(box.Min.MaxAbs, box.Max.MaxAbs));
            var far = new bool[Samples];
            var behind = new bool[Samples];     // far, and the result is within reach but behind a wall
            var inputTree = new DMeshAABBTree3(input, true);
            var resultTree = new DMeshAABBTree3(result, true);
            AlphaWrapVertexRounds.Run(team, (Samples + Chunk - 1) / Chunk, chunk => {
                if (stop()) return;
                int end = Math.Min(Samples, (chunk + 1) * Chunk);
                for (int i = chunk * Chunk; i < end; ++i)
                    far[i] = is_there(resultTree, inputTree, points[i], reach, step, out behind[i]) == false;
            });
            if (stop())
                return double.NaN;
            int farCount = 0;
            foreach (bool f in far)
                if (f) ++farCount;
            Vector3d[] directions = sphere(Directions);
            // (not every n-th: that falls in step with an input of equal parts, and always asks the same place of each)
            double farPart = Math.Min(1.0, (double)MaxFar / Math.Max(1, farCount)), nearPart = 1.0 / NearStride;
            int atFar = 0, atNear = 0, askedFar = 0;
            var asked = new List<KeyValuePair<int, int>>();     // (cell, point)
            for (int i = 0; i < Samples; ++i)
                if (far[i] ? fraction(atFar++ * GoldenRatio) < farPart : fraction(atNear++ * GoldenRatio) < nearPart) {
                    asked.Add(new KeyValuePair<int, int>(cell_of(points[i], box), i));
                    if (far[i]) ++askedFar;
                }
            asked.Sort((x, y) => x.Key != y.Key ? x.Key.CompareTo(y.Key) : x.Value.CompareTo(y.Value));
            bool[] seen = new bool[asked.Count], kept = new bool[asked.Count];
            using (var blocked = new System.Threading.ThreadLocal<int[]>(() => { var none = new int[Directions]; for (int k = 0; k < Directions; ++k) none[k] = DMesh3.InvalidID; return none; })) {
                AlphaWrapVertexRounds.Run(team, (asked.Count + AskedChunk - 1) / AskedChunk, chunk => {
                    if (stop()) return;
                    int end = Math.Min(asked.Count, (chunk + 1) * AskedChunk);
                    for (int k = chunk * AskedChunk; k < end; ++k)
                        seen[k] = sees(inputTree, points[asked[k].Value], step, directions, blocked.Value, behind[asked[k].Value] ? resultTree : null, reach, out kept[k]);
                });
            }
            if (stop())
                return double.NaN;
            int lostFar = 0, keptFar = 0, seenNear = 0;
            for (int k = 0; k < seen.Length; ++k)
                if (seen[k]) {
                    if (far[asked[k].Value] == false) ++seenNear;
                    else if (kept[k]) ++keptFar;
                    else ++lostFar;
                }
            double ofFar = askedFar == 0 ? 0 : (double)farCount / askedFar, ofNear = asked.Count == askedFar ? 0 : (double)(Samples - farCount) / (asked.Count - askedFar);
            double lost = ofFar * lostFar, there = ofFar * keptFar + ofNear * seenNear;
            return lost / (lost + there);      // (0 / 0 is NaN)
        }

        // the result has a triangle within reach of p whose nearest point can be reached from p in a straight line that does not pass through the input
        static bool is_there(DMeshAABBTree3 result, DMeshAABBTree3 input, Vector3d p, double reach, double step, out bool behind)
        {
            behind = false;
            int nearest = result.FindNearestTriangle(p, reach);
            if (nearest == DMesh3.InvalidID)
                return false;
            if (is_open(result.Mesh, nearest, input, p, reach, step))
                return true;
            // behind a wall: is there any other?
            bool found = false;
            result.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                NextBoxDF = (b, depth) => found == false && b.DistanceSquared(p) <= reach * reach,
                NextTriangleF = t => { if (found == false && t != nearest) found = is_open(result.Mesh, t, input, p, reach, step); }
            });
            behind = found == false;
            return found;
        }

        static bool is_open(DMesh3 result, int t, DMeshAABBTree3 input, Vector3d p, double reach, double step)
        {
            Vector3d a = result.GetTriVertex(t, 0), b = result.GetTriVertex(t, 1), c = result.GetTriVertex(t, 2);
            var q = new DistPoint3Triangle3(p, new Triangle3d(a, b, c));
            if (q.GetSquared() > reach * reach)
                return false;
            // (the length of the way itself, not of the squared distance: far from the origin the way can round to 0 where the distance does not, and then there is no direction for a ray)
            Vector3d way = q.TriangleClosest - p;
            double distance = way.Length;
            // (p lies on the input up to rounding, and a fitted result does too)
            return distance <= 2 * step || input.FindNearestHitTriangle(new Ray3d(p + (step / distance) * way, way / distance), distance - 2 * step) == DMesh3.InvalidID;
        }

        // the place of p along a curve through the box that keeps near points together (Morton order): the points are asked in this order, as neighbours are mostly blocked by the same triangles
        static int cell_of(Vector3d p, AxisAlignedBox3d box)
        {
            Vector3d q = (p - box.Min) * (1023 / box.MaxDim);
            int code = 0;
            for (int bit = 9; bit >= 0; --bit)
                for (int axis = 0; axis < 3; ++axis)
                    code = 2 * code + (((int)q[axis] >> bit) & 1);
            return code;
        }

        // Samples points, each for the same area; null if there is no area
        static Vector3d[] spread(DMesh3 mesh)
        {
            int n = mesh.TriangleCount, at = 0;
            var ids = new int[n];
            var upTo = new double[n];
            double total = 0;
            foreach (int t in mesh.TriangleIndices()) {
                double area = mesh.GetTriArea(t);
                if (area > 0)
                    total += area;
                ids[at] = t;
                upTo[at++] = total;
            }
            if (!(total > 0) || double.IsInfinity(total))
                return null;
            var points = new Vector3d[Samples];
            at = 0;
            for (int i = 0; i < Samples; ++i) {
                double target = (i + 0.5) / Samples * total;
                while (at + 1 < n && upTo[at] < target)
                    ++at;
                // (R2, the sequence of the plastic number: even within one large triangle and over many small ones)
                double u = Math.Sqrt(fraction(0.5 + i * 0.7548776662466927)), v = fraction(0.5 + i * 0.5698402909980532);
                Vector3d a = mesh.GetTriVertex(ids[at], 0), b = mesh.GetTriVertex(ids[at], 1), c = mesh.GetTriVertex(ids[at], 2);
                points[i] = (1 - u) * a + u * (1 - v) * b + u * v * c;
            }
            return points;
        }

        static double fraction(double x) { return x - Math.Floor(x); }

        // (blocked: the triangle that was last in the way of each direction. It is asked first, as it mostly is in the way of the next point too. Any hit blocks, so the answer does not depend on it)
        // behind: null, or the result, which is near p but not with the nearest point of any triangle. kept: it is within reach in a direction that is free after all
        static bool sees(DMeshAABBTree3 tree, Vector3d p, double step, Vector3d[] directions, int[] blocked, DMeshAABBTree3 behind, double reach, out bool kept)
        {
            kept = false;
            bool seen = false;
            for (int k = 0; k < directions.Length; ++k) {
                var ray = new Ray3d(p + step * directions[k], directions[k], true);
                if (tree.HitsAnyTriangle(ray, ref blocked[k]))
                    continue;
                seen = true;
                if (behind == null)
                    return true;
                if (behind.FindNearestHitTriangle(ray, reach) != DMesh3.InvalidID) {
                    kept = true;
                    return true;
                }
            }
            return seen;
        }

        // directions spread evenly over the sphere (Fibonacci lattice), each far from the one before: a point that can be seen mostly needs one or two
        // (4.236 keeps all 256 far from common planes: 0.22 degrees from those along the axes, 0.08 at 45 degrees and across the space diagonals, 0.04 for turns by 5 to 85 degrees about an axis.
        // A direction in the plane of a contact between two parts, or of an inner wall, slides along its faces and gets out without a hit; one close to it sees into a contact with a tiny gap)
        static Vector3d[] sphere(int count)
        {
            var directions = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                int k = i * 157 % count;
                double z = 1 - (2 * k + 1.0) / count, r = Math.Sqrt(1 - z * z), angle = 4.236 + k * Math.PI * (3 - Math.Sqrt(5));
                directions[i] = new Vector3d(r * Math.Cos(angle), r * Math.Sin(angle), z);
            }
            return directions;
        }
    }
}
