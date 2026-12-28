using System;
using System.Collections.Generic;
using System.Linq;

namespace g3
{
    public struct CurveSample
    {
        public Vector3d position;
        public Vector3d tangent;
        public CurveSample(Vector3d p, Vector3d t) {
            position = p; tangent = t;
        }
    }

    /// <summary> A curve by its arc length: the position there, and the direction of the curve as a unit vector. </summary>
    public interface IArcLengthParam
    {
        double ArcLength { get; }
        CurveSample Sample(double fArcLen);
    }



    /// <summary>
    /// The polyline through the samples (at least one) by its arc length. The tangent at an inner sample is the direction between its two
    /// neighbours, and is blended along the segments; where that has no direction, eg at the tip of a spike, it is the direction of the
    /// segment. It always has unit length, or is zero if all samples are the same point.
    /// </summary>
    public class SampledArcLengthParam : IArcLengthParam
    {
        double[] arc_len;
        Vector3d[] positions;

        /// <param name="samples">the points of the polyline</param>
        /// <param name="nCountHint">expected number of samples, to reserve memory; any number is right</param>
        public SampledArcLengthParam(IEnumerable<Vector3d> samples, int nCountHint = -1)
        {
            List<Vector3d> points = new List<Vector3d>(Math.Max(Math.Min(nCountHint, 1 << 20), 0));
            points.AddRange(samples);
            if (points.Count == 0)
                throw new ArgumentException("SampledArcLengthParam: no samples", "samples");
            positions = points.ToArray();
            arc_len = new double[positions.Length];
            for (int i = 1; i < positions.Length; ++i)
                arc_len[i] = arc_len[i - 1] + (positions[i] - positions[i - 1]).Length;
        }


        public double ArcLength
        {
            get { return arc_len[arc_len.Length - 1]; }
        }


        public CurveSample Sample(double f)
        {
            if (f <= 0)
                return new CurveSample(new Vector3d(positions[0]), tangent(0));

            int N = arc_len.Length;
            if (f >= arc_len[N - 1])
                return new CurveSample(new Vector3d(positions[N-1]), tangent(N-1));

            for (int k = 0; k < N; ++k) {
                if (f < arc_len[k]) {
                    int a = k - 1;
                    int b = k;
                    double t = (f - arc_len[a]) / (arc_len[b] - arc_len[a]);
                    return new CurveSample(Vector3d.Lerp(positions[a], positions[b], t), blend_tangents(a, t));
                }
            }

            throw new ArgumentException("SampledArcLengthParam.Sample: somehow arc len is outside any possible range");
        }


        // unit vector from a to b, zero only if they are equal (Normalized is zero below MathUtil.Epsilon)
        static Vector3d direction(Vector3d a, Vector3d b)
        {
            Vector3d v = b - a, n = v.Normalized;
            double largest = Math.Max(Math.Max(Math.Abs(v.x), Math.Abs(v.y)), Math.Abs(v.z));
            return (n == Vector3d.Zero && largest > 0) ? (v / largest).Normalized : n;
        }


        // the direction at fraction t of the segment from i to i+1, which has a length
        Vector3d blend_tangents(int i, double t)
        {
            Vector3d along = direction(positions[i], positions[i + 1]);
            Vector3d t0 = tangent(i), t1 = tangent(i + 1);
            if (t0 == Vector3d.Zero)
                t0 = along;
            if (t1 == Vector3d.Zero)
                t1 = along;
            Vector3d blend = Vector3d.Lerp(t0, t1, t);
            return (blend.Length > MathUtil.ZeroTolerance) ? blend.Normalized : along;     // (opposite tangents cancel)
        }


        protected Vector3d tangent(int i)
        {
            // (samples can repeat the first or the last point: take the next one that is another point)
            int N = arc_len.Length;
            if (i == 0) {
                int next = 1;
                while (next < N && positions[next] == positions[0])
                    next++;
                return (next < N) ? direction(positions[0], positions[next]) : Vector3d.Zero;
            } else if (i == N - 1) {
                int prev = N - 2;
                while (prev >= 0 && positions[prev] == positions[N - 1])
                    prev--;
                return (prev >= 0) ? direction(positions[prev], positions[N - 1]) : Vector3d.Zero;
            } else
                return direction(positions[i - 1], positions[i + 1]);
        }
    }






    public struct CurveSample2d
    {
        public Vector2d position;
        public Vector2d tangent;
        public CurveSample2d(Vector2d p, Vector2d t)
        {
            position = p; tangent = t;
        }
    }


    public interface IArcLengthParam2d
    {
        double ArcLength { get; }
        CurveSample2d Sample(double fArcLen);
    }


    /// <summary>
    /// The polyline through the samples (at least one) by its arc length. The tangent at an inner sample is the direction between its two
    /// neighbours, and is blended along the segments; where that has no direction, eg at the tip of a spike, it is the direction of the
    /// segment. It always has unit length, or is zero if all samples are the same point.
    /// </summary>
    public class SampledArcLengthParam2d : IArcLengthParam2d
    {
        double[] arc_len;
        Vector2d[] positions;

        /// <param name="samples">the points of the polyline</param>
        /// <param name="nCountHint">expected number of samples, to reserve memory; any number is right</param>
        public SampledArcLengthParam2d(IEnumerable<Vector2d> samples, int nCountHint = -1)
        {
            List<Vector2d> points = new List<Vector2d>(Math.Max(Math.Min(nCountHint, 1 << 20), 0));
            points.AddRange(samples);
            if (points.Count == 0)
                throw new ArgumentException("SampledArcLengthParam2d: no samples", "samples");
            positions = points.ToArray();
            arc_len = new double[positions.Length];
            for (int i = 1; i < positions.Length; ++i)
                arc_len[i] = arc_len[i - 1] + (positions[i] - positions[i - 1]).Length;
        }


        public double ArcLength {
            get { return arc_len[arc_len.Length - 1]; }
        }

        public CurveSample2d Sample(double f)
        {
            if (f <= 0)
                return new CurveSample2d(new Vector2d(positions[0]), tangent(0));

            int N = arc_len.Length;
            if (f >= arc_len[N - 1])
                return new CurveSample2d(new Vector2d(positions[N - 1]), tangent(N - 1));

            for (int k = 0; k < N; ++k) {
                if (f < arc_len[k]) {
                    int a = k - 1;
                    int b = k;
                    double t = (f - arc_len[a]) / (arc_len[b] - arc_len[a]);
                    return new CurveSample2d(Vector2d.Lerp(positions[a], positions[b], t), blend_tangents(a, t));
                }
            }

            throw new ArgumentException("SampledArcLengthParam2d.Sample: somehow arc len is outside any possible range");
        }


        // unit vector from a to b, zero only if they are equal (Normalized is zero below MathUtil.Epsilon)
        static Vector2d direction(Vector2d a, Vector2d b)
        {
            Vector2d v = b - a, n = v.Normalized;
            double largest = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            return (n == Vector2d.Zero && largest > 0) ? (v / largest).Normalized : n;
        }


        // the direction at fraction t of the segment from i to i+1, which has a length
        Vector2d blend_tangents(int i, double t)
        {
            Vector2d along = direction(positions[i], positions[i + 1]);
            Vector2d t0 = tangent(i), t1 = tangent(i + 1);
            if (t0 == Vector2d.Zero)
                t0 = along;
            if (t1 == Vector2d.Zero)
                t1 = along;
            Vector2d blend = Vector2d.Lerp(t0, t1, t);
            return (blend.Length > MathUtil.ZeroTolerance) ? blend.Normalized : along;     // (opposite tangents cancel)
        }


        protected Vector2d tangent(int i)
        {
            // (samples can repeat the first or the last point: take the next one that is another point)
            int N = arc_len.Length;
            if (i == 0) {
                int next = 1;
                while (next < N && positions[next] == positions[0])
                    next++;
                return (next < N) ? direction(positions[0], positions[next]) : Vector2d.Zero;
            } else if (i == N - 1) {
                int prev = N - 2;
                while (prev >= 0 && positions[prev] == positions[N - 1])
                    prev--;
                return (prev >= 0) ? direction(positions[prev], positions[N - 1]) : Vector2d.Zero;
            } else
                return direction(positions[i - 1], positions[i + 1]);
        }
    }



}
