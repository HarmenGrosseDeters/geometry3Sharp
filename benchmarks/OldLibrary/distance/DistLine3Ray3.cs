using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    // ported from WildMagic 5 
    // https://www.geometrictools.com/Downloads/Downloads.html

    public class DistLine3Ray3
    {
        Line3d line;
        public Line3d Line
        {
            get { return line; }
            set { line = value; DistanceSquared = -1.0; }
        }

        Ray3d ray;
        public Ray3d Ray
        {
            get { return ray; }
            set { ray = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;

        public Vector3d LineClosest;
        public double LineParameter;
        public Vector3d RayClosest;
        public double RayParameter;


        public DistLine3Ray3(Ray3d rayIn, Line3d LineIn)
        {
            this.ray = rayIn; this.line = LineIn;
        }

        static public double MinDistance(Ray3d r, Line3d s)
        {
            return new DistLine3Ray3(r, s).Get();
        }
        static public double MinDistanceLineParam(Ray3d r, Line3d s)
        {
            return new DistLine3Ray3(r, s).Compute().LineParameter;
        }


        public DistLine3Ray3 Compute()
        {
            GetSquared();
            return this;
        }

        public double Get()
        {
            return Math.Sqrt(GetSquared());
        }


        public double GetSquared ()
        {
            if (DistanceSquared >= 0)
                return DistanceSquared;

            Vector3d d0 = NearParallelDistance.UnitDirection(line.Direction, out double length0);
            Vector3d d1 = NearParallelDistance.UnitDirection(ray.Direction, out double length1);
            Vector3d kDiff = line.Origin - ray.Origin;
            double a01 = -d0.Dot(d1);
            double b0 = kDiff.Dot(d0);
            double c = kDiff.LengthSquared;
            double det = Math.Abs(1.0 - a01 * a01);
            double b1, s0, s1, sqrDist;

            if (det >= NearParallelDistance.SmallDetThreshold) {
                b1 = -kDiff.Dot(d1);
                s1 = a01 * b0 - b1;

                if (s1 >= (double)0) {
                    // Two interior points are closest, one on line and one on ray.
                    double invDet = ((double)1) / det;
                    s0 = (a01 * b1 - b0) * invDet;
                    s1 *= invDet;
                    sqrDist = s0 * (s0 + a01 * s1 + ((double)2) * b0) +
                        s1 * (a01 * s0 + s1 + ((double)2) * b1) + c;
                } else {
                    // Origin of ray and interior point of line are closest.
                    s0 = -b0;
                    s1 = (double)0;
                    sqrDist = b0 * s0 + c;
                }

                if (Math.Max(c, Math.Max(s0 * s0, s1 * s1)) > NearParallelDistance.CancelFactor * sqrDist) {
                    if (NearParallelDistance.TryFind3D(
                        line.Origin, d0, double.NegativeInfinity, double.PositiveInfinity,
                        ray.Origin, d1, 0, double.PositiveInfinity,
                            out double gteS0, out double gteS1, out double gteSqrDist)) {
                        s0 = gteS0; s1 = gteS1; sqrDist = gteSqrDist;
                    } else if (NearParallelDistance.TryRecomputeCancelled3D(      // (a segment that is a point has no direction)
                            c, sqrDist, line.Origin, d0, s0, ray.Origin, d1, s1, out double pointSqrDist)) {
                        sqrDist = pointSqrDist;
                    }
                }
            } else if (NearParallelDistance.TryFind3D(
                           line.Origin, d0, double.NegativeInfinity, double.PositiveInfinity,
                           ray.Origin, d1, 0, double.PositiveInfinity,
                           out s0, out s1, out sqrDist)) {
                // Small angle (det < SmallDetThreshold) but not parallel: solved after GTE (R65).
            } else {
                // Lines are parallel, closest pair with one point at ray origin.
                s0 = -b0;
                s1 = (double)0;
                sqrDist = b0 * s0 + c;
                if (NearParallelDistance.TryRecomputeCancelled3D(
                        c, sqrDist, line.Origin, d0, s0, ray.Origin, d1, s1,
                        out double directSqrDist)) {
                    sqrDist = directSqrDist;
                }
            }

            LineParameter = s0 / length0;
            RayParameter = s1 / length1;
            LineClosest = line.Origin + LineParameter * line.Direction;
            RayClosest = ray.Origin + RayParameter * ray.Direction;

            // Account for numerical round-off errors.
            if (sqrDist < (double)0) {
                sqrDist = (double)0;
            }
            DistanceSquared = sqrDist;

            return sqrDist;
        }



    }
}
