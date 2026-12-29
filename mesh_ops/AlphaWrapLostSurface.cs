using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        /// <summary>
        /// How much of the input's shape the wrap closed over: the share of the input's surface that one can see from outside and that lies deeper under Result than the offset explains, by more than LostSurfaceDepth
        /// times the diagonal of the input. Eg the walls of a slot narrower than about 2 * UsedAlpha, or a corner that a large alpha rounds. 0: all of it is there. Surface that is hidden inside the input counts on
        /// neither side of the share. A sampled value, good to about a tenth of itself where it is above 1 %; it changes neither Result nor Status. NaN if it was not measured: no Result, no triangles with an area (eg a point
        /// cloud), or a cancel (CancelF) after the wrap was finished, which ends the measure only. NaN too for a wrap that another operation of the library made as a step (MeshRobustRepair, MeshTetrahedralization).
        /// It does not say that the wrap failed: closing what is narrower than alpha is what a wrap is for. If the shape matters, set a smaller Alpha
        /// </summary>
        public double LostSurfaceShare { get; private set; } = double.NaN;
        /// <summary> LostSurfaceShare is above LostSurfaceMarkShare: the wrap closed over shape that one can see in the input. false also where nothing was measured </summary>
        public bool LostSurface { get { return LostSurfaceShare > LostSurfaceMarkShare; } }
        /// <summary> the share above which LostSurface is true (chosen on 292 real files, #4466) </summary>
        public const double LostSurfaceMarkShare = 0.0015;
        /// <summary> LostSurfaceShare: surface counts as lost from this depth on, beyond the offset, relative to the diagonal of the input </summary>
        public const double LostSurfaceDepth = 0.005;

        // (a stage of another operation has its own measures, or none that needs this one)
        internal bool MeasureLostSurface = true;

        // on the final Result, in the coordinates of the input
        void measure_lost_surface()
        {
            if (MeasureLostSurface == false || Result == null || Mesh == null || (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached))
                return;
            phaseTimer.Restart();
            // (a fitted surface lies on the input)
            double explained = FitReport != null && FitReport.KeptPlainWrap == false ? 0 : UsedOffset;
            double diagonal = MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength;
            LostSurfaceShare = AlphaWrapLostSurface.Share(Mesh, Result, explained + LostSurfaceDepth * diagonal, team, cancelled);
            end_phase("lost_surface");
        }
    }

    /// <summary>
    /// The share of the surface of an input, of what one can see of it from outside, that is farther than reach from a result (MeshAlphaWrap.LostSurfaceShare). Points spread evenly over the area; one can be seen if a
    /// ray from it in one of a fixed set of directions leaves the input without a hit. No triangle direction and no winding number is used, so the input can be any soup. The points and directions are fixed, and the sums are
    /// of whole numbers: the same value for any number of threads, and for an input scaled by a power of two.
    /// </summary>
    internal static class AlphaWrapLostSurface
    {
        internal const int Samples = 40000, Directions = 256;
        // Whether a point can be seen takes one or two rays where it can and Directions of them where it is hidden, so only some are asked: every NearStride-th of those that are not lost, which only
        // tell how much there is to see, and at most MaxFar of the others
        const int NearStride = 32, MaxFar = 4000;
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
            var far = new bool[Samples];
            var resultTree = new DMeshAABBTree3(result, true);
            AlphaWrapVertexRounds.Run(team, (Samples + Chunk - 1) / Chunk, chunk => {
                if (stop()) return;
                int end = Math.Min(Samples, (chunk + 1) * Chunk);
                for (int i = chunk * Chunk; i < end; ++i)
                    far[i] = resultTree.FindNearestTriangle(points[i], reach) == DMesh3.InvalidID;
            });
            if (stop())
                return double.NaN;
            int farCount = 0;
            foreach (bool f in far)
                if (f) ++farCount;
            var inputTree = new DMeshAABBTree3(input, true);
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(input);
            double step = 1e-6 * box.DiagonalLength;
            Vector3d[] directions = sphere(Directions);
            int farStride = (farCount + MaxFar - 1) / MaxFar, atFar = 0, atNear = 0;
            var asked = new List<KeyValuePair<int, int>>();     // (cell, point)
            for (int i = 0; i < Samples; ++i)
                if (far[i] ? atFar++ % farStride == 0 : atNear++ % NearStride == 0)
                    asked.Add(new KeyValuePair<int, int>(cell_of(points[i], box), i));
            asked.Sort((x, y) => x.Key != y.Key ? x.Key.CompareTo(y.Key) : x.Value.CompareTo(y.Value));
            var seen = new bool[asked.Count];
            using (var blocked = new System.Threading.ThreadLocal<int[]>(() => { var none = new int[Directions]; for (int k = 0; k < Directions; ++k) none[k] = DMesh3.InvalidID; return none; })) {
                AlphaWrapVertexRounds.Run(team, (asked.Count + AskedChunk - 1) / AskedChunk, chunk => {
                    if (stop()) return;
                    int end = Math.Min(asked.Count, (chunk + 1) * AskedChunk);
                    for (int k = chunk * AskedChunk; k < end; ++k)
                        seen[k] = sees(inputTree, points[asked[k].Value], step, directions, blocked.Value);
                });
            }
            if (stop())
                return double.NaN;
            long lost = 0, there = 0;
            for (int k = 0; k < seen.Length; ++k)
                if (seen[k]) {
                    if (far[asked[k].Value]) lost += farStride;
                    else there += NearStride;
                }
            return lost + there > 0 ? (double)lost / (lost + there) : double.NaN;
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
        static bool sees(DMeshAABBTree3 tree, Vector3d p, double step, Vector3d[] directions, int[] blocked)
        {
            for (int k = 0; k < directions.Length; ++k)
                if (tree.HitsAnyTriangle(new Ray3d(p + step * directions[k], directions[k], true), ref blocked[k]) == false)
                    return true;
            return false;
        }

        // directions spread evenly over the sphere (Fibonacci lattice), each far from the one before: a point that can be seen mostly needs one or two
        static Vector3d[] sphere(int count)
        {
            var directions = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                int k = i * 157 % count;
                double z = 1 - (2 * k + 1.0) / count, r = Math.Sqrt(1 - z * z), angle = k * Math.PI * (3 - Math.Sqrt(5));
                directions[i] = new Vector3d(r * Math.Cos(angle), r * Math.Sin(angle), z);
            }
            return directions;
        }
    }
}
