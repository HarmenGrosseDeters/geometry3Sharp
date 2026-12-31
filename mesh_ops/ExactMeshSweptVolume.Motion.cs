// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    public partial class ExactMeshSweptVolume
    {
        /// <summary>
        /// The screw motion between two poses of the tool, in the work frame: the turn by Angle about Axis (in [0, pi), the short way) and the travel along it, both at constant speed. The axis
        /// line is not stored: for small angles it lies far away. docs/algorithms/SWEPT_VOLUME_ALGORITHM.md sections 3, 6 and 8 have the formulas and proofs.
        /// </summary>
        internal struct ScrewMotion
        {
            public Quaterniond Start, End;          // unit quaternions
            public Vector3d From, To;               // the places of the tool's reference point (0 in tool coordinates)
            public double Angle, Travel;
            public Vector3d Axis;
            Vector3d across;                        // To - From without the part along the axis
            Vector3d speed;                         // of the reference point at the start, per motion

            /// <summary> A turn below this is taken as none: it moves no point by more than a last digit of the way. </summary>
            const double NoTurn = 1e-15;
            /// <summary> A turn closer to a half turn than this has no shorter direction. </summary>
            const double HalfTurnMargin = 1e-6;

            /// <summary> false: the poses differ by a half turn. </summary>
            public static bool Between(Quaterniond start, Vector3d from, Quaterniond end, Vector3d to, out ScrewMotion motion)
            {
                motion = new ScrewMotion { Start = start, End = end, From = from, To = to };
                Quaterniond turn = end * start.Conjugate();
                if (turn.w < 0)
                    turn = -turn;
                var v = new Vector3d(turn.x, turn.y, turn.z);
                double sine = v.Length;
                motion.Angle = 2 * CoreMath.Atan2(sine, turn.w);
                if (motion.Angle > Math.PI - HalfTurnMargin)
                    return false;
                Vector3d d = to - from;
                if (motion.Angle < NoTurn) {
                    motion.Angle = 0;
                    motion.across = motion.speed = d;
                    return true;
                }
                motion.Axis = v / sine;
                motion.Travel = d.Dot(motion.Axis);
                motion.across = d - motion.Travel * motion.Axis;
                double half = motion.Angle / 2;
                motion.speed = motion.Travel * motion.Axis + half / CoreMath.Sin(half) * turned(motion.across, motion.Axis, -half);
                return true;
            }

            static Vector3d turned(Vector3d v, Vector3d axis, double angle)
            {
                double c = CoreMath.Cos(angle), s = CoreMath.Sin(angle);
                return c * v + s * axis.Cross(v) + (1 - c) * axis.Dot(v) * axis;
            }

            /// <summary> The pose at step k of n. The first and the last one are the given poses. </summary>
            public void Pose(int k, int n, out Quaterniond rotation, out Vector3d origin)
            {
                if (k == 0 || k == n) {
                    rotation = k == 0 ? Start : End;
                    origin = k == 0 ? From : To;
                    return;
                }
                double s = (double)k / n;
                if (Angle == 0) {
                    rotation = Start;
                    origin = From + s * across;
                    return;
                }
                double part = s * Angle / 2, half = Angle / 2;
                double c = CoreMath.Cos(part), w = CoreMath.Sin(part);
                rotation = (new Quaterniond(w * Axis.x, w * Axis.y, w * Axis.z, c) * Start).Normalized;
                // the chord from the start of an arc to a point on it
                origin = From + s * Travel * Axis + CoreMath.Sin(part) / CoreMath.Sin(half) * turned(across, Axis, part - half);
            }

            /// <summary> The velocity of the point that is at x at the start, per motion. </summary>
            public Vector3d VelocityAtStart(Vector3d x)
            {
                return Angle == 0 ? speed : Angle * Axis.Cross(x - From) + speed;
            }

            /// <summary>
            /// The points that, with the two ends p0 and p1, span a triangle or tetrahedron around the way of a point in one of n steps: none, one or two. Offsets below unit
            /// (the grid) are left out.
            /// </summary>
            public int TangentPoints(Vector3d p0, Vector3d p1, int n, double unit, out Vector3d low, out Vector3d high)
            {
                low = high = p0;
                if (Angle == 0)
                    return 0;
                Vector3d chord = p1 - p0;
                double height = chord.Dot(Axis);
                Vector3d flat = chord - height * Axis;
                double b = Angle / (2 * n), tan = CoreMath.Tan(b);
                Vector3d q = 0.5 * (p0 + p1) + 0.5 * tan * flat.Cross(Axis);
                double d = TravelOffset(n);
                if (tan * flat.Length < unit && d < unit)
                    return 0;
                if (d < unit) {
                    low = high = q;
                    return 1;
                }
                low = q - d * Axis;
                high = q + d * Axis;
                return 2;
            }

            double TravelOffset(int n)
            {
                double b = Angle / (2 * n);
                return Math.Max(0, 0.5 * Math.Abs(Travel) / n * (CoreMath.Tan(b) / b - 1));
            }

            /// <summary> Fewest steps for which the hulls stay finite and well inside 180 degrees per step. </summary>
            public int LeastSteps { get { return Angle > Math.PI / 2 ? 2 : 1; } }

            /// <summary>
            /// The bound of section 8 on the distance of any point of a step's hull from the true way. length: largest distance of two corners of the piece seen along the axis;
            /// radius: largest distance of a corner from the axis
            /// </summary>
            public double ExcessBound(double length, double radius, int n)
            {
                if (Angle == 0)
                    return 0;
                double b = Angle / (2 * n), sin = CoreMath.Sin(b), cos = CoreMath.Cos(b);
                double versed = sin * sin / (1 + cos);          // 1 - cos b without cancellation
                return 0.5 * sin * length + radius * (versed / cos + versed + 0.065 * b * b * b) + TravelOffset(n);
            }

            /// <summary>
            /// length and radius for ExcessBound, of the corners x at the start. Where the axis passes beside the piece, a point left behind along its own way counts as reached at another
            /// time, so only distances across that way count (section 8).
            /// </summary>
            public void Measure(Vector3d[] x, out double length, out double radius)
            {
                length = radius = 0;
                if (Angle == 0)
                    return;
                var flat = new Vector3d[x.Length];              // the direction of the way seen along the axis; its length is the radius
                Vector3d mean = Vector3d.Zero;
                for (int i = 0; i < x.Length; ++i) {
                    Vector3d v = VelocityAtStart(x[i]);
                    flat[i] = (v - v.Dot(Axis) * Axis) / Angle;
                    radius = Math.Max(radius, flat[i].Length);
                    mean += flat[i] / x.Length;
                }
                double spread = 0;
                foreach (Vector3d f in flat)
                    spread = Math.Max(spread, (f - mean).Length);
                length = 2 * spread;
                double nearest = mean.Length - spread, half = Angle / 2;
                bool pairs = x.Length <= MostCornersForPairs;
                // (flat is the place seen from the axis, turned by a right angle: along the mean is along the way, seen from the axis)
                double share = 1, turnedBy = 0;
                Vector3d way = Vector3d.Zero;
                bool beside = pairs && nearest > length;
                if (beside) {
                    double pitch = Math.Abs(Travel) / (2 * CoreMath.Sin(half));
                    share = pitch / Math.Sqrt(pitch * pitch + nearest * nearest);
                    double sine = spread / mean.Length;         // of the angle under which the piece is seen from the axis, to one side
                    turnedBy = Math.Sqrt(2 * sine * sine / (1 + Math.Sqrt(1 - sine * sine)));       // 2 sin(angle / 2)
                    way = mean / mean.Length;
                }
                if (!pairs)
                    return;
                length = 0;
                for (int i = 0; i < x.Length; ++i)
                    for (int j = 0; j < i; ++j) {
                        Vector3d d = flat[i] - flat[j];
                        double most = d.Length;
                        if (beside) {
                            double radial = d.Dot(way);
                            most = Math.Min(most, Math.Sqrt((d - radial * way).LengthSquared + share * share * radial * radial) + turnedBy * most);
                        }
                        length = Math.Max(length, most);
                    }
            }

            const int MostCornersForPairs = 2000;
        }
    }
}
