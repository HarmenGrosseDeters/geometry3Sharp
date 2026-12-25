using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    // ported from WildMagic 5 
    // https://www.geometrictools.com/Downloads/Downloads.html

    public class DistRay3Ray3
    {
        Ray3d ray1;
        public Ray3d Ray1
        {
            get { return ray1; }
            set { ray1 = value; DistanceSquared = -1.0; }
        }

        Ray3d ray2;
        public Ray3d Ray2
        {
            get { return ray2; }
            set { ray2 = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;

        public Vector3d Ray1Closest;
        public double Ray1Parameter;
        public Vector3d Ray2Closest;
        public double Ray2Parameter;


        public DistRay3Ray3(Ray3d ray1, Ray3d ray2)
        {
            this.ray1 = ray1; this.ray2 = ray2;
        }

        static public double MinDistance(Ray3d r1, Ray3d r2) {
            return new DistRay3Ray3(r1, r2).Get();
        }
        static public double MinDistanceRay2Param(Ray3d r1, Ray3d r2) {
            return new DistRay3Ray3(r1, r2).Compute().Ray2Parameter;
        }


        public DistRay3Ray3 Compute() {
            GetSquared();
            return this;
        }

        public double Get()
        {
            return Math.Sqrt(GetSquared());
        }


        public double GetSquared()
        {
            if (DistanceSquared >= 0)
                return DistanceSquared;

            Vector3d d0 = NearParallelDistance.UnitDirection(ray1.Direction, out double length0);
            Vector3d d1 = NearParallelDistance.UnitDirection(ray2.Direction, out double length1);
            Vector3d diff = ray1.Origin - ray2.Origin;
            double a01 = -d0.Dot(d1);
            double b0 = diff.Dot(d0);
            double c = diff.LengthSquared;
            double det = Math.Abs(1.0 - a01 * a01);
            double b1, s0, s1, sqrDist;

            if (det >= NearParallelDistance.SmallDetThreshold) {
                // Rays are not parallel.
                b1 = -diff.Dot(d1);
                s0 = a01 * b1 - b0;
                s1 = a01 * b0 - b1;

                if (s0 >= 0) {
                    if (s1 >= 0) { // region 0 (interior)
                        // Minimum at two interior points of rays.
                        double invDet = (1.0) / det;
                        s0 *= invDet;
                        s1 *= invDet;
                        sqrDist = s0 * (s0 + a01 * s1 + (2.0) * b0) +
                            s1 * (a01 * s0 + s1 + (2.0) * b1) + c;
                    } else { // region 3 (side)
                        s1 = 0;
                        if (b0 >= 0) {
                            s0 = 0;
                            sqrDist = c;
                        } else {
                            s0 = -b0;
                            sqrDist = b0 * s0 + c;
                        }
                    }
                } else {
                    if (s1 >= 0) {  // region 1 (side)
                        s0 = 0;
                        if (b1 >= 0) {
                            s1 = 0;
                            sqrDist = c;
                        } else {
                            s1 = -b1;
                            sqrDist = b1 * s1 + c;
                        }
                    } else {  // region 2 (corner)
                        if (b0 < 0) {
                            s0 = -b0;
                            s1 = 0;
                            sqrDist = b0 * s0 + c;
                        } else {
                            s0 = 0;
                            if (b1 >= 0) {
                                s1 = 0;
                                sqrDist = c;
                            } else {
                                s1 = -b1;
                                sqrDist = b1 * s1 + c;
                            }
                        }
                    }
                }

                if (Math.Max(c, Math.Max(s0 * s0, s1 * s1)) > NearParallelDistance.CancelFactor * sqrDist) {
                    if (NearParallelDistance.TryFind3D(
                        ray1.Origin, d0, 0, double.PositiveInfinity,
                        ray2.Origin, d1, 0, double.PositiveInfinity,
                            out double gteS0, out double gteS1, out double gteSqrDist)) {
                        s0 = gteS0; s1 = gteS1; sqrDist = gteSqrDist;
                    } else if (NearParallelDistance.TryRecomputeCancelled3D(      // (a segment that is a point has no direction)
                            c, sqrDist, ray1.Origin, d0, s0, ray2.Origin, d1, s1, out double pointSqrDist)) {
                        sqrDist = pointSqrDist;
                    }
                }
            } else if (NearParallelDistance.TryFind3D(
                           ray1.Origin, d0, 0, double.PositiveInfinity,
                           ray2.Origin, d1, 0, double.PositiveInfinity,
                           out s0, out s1, out sqrDist)) {
                // Small angle (det < SmallDetThreshold) but not parallel: solved after GTE (R65).
            } else {
                // Rays are parallel.
                if (a01 > 0) {
                    // Opposite direction vectors.
                    s1 = 0;
                    if (b0 >= 0) {
                        s0 = 0;
                        sqrDist = c;
                    } else {
                        s0 = -b0;
                        sqrDist = b0 * s0 + c;
                    }
                } else {
                    // Same direction vectors.
                    if (b0 >= 0) {
                        b1 = -diff.Dot(d1);
                        s0 = 0;
                        s1 = -b1;
                        sqrDist = b1 * s1 + c;
                    } else {
                        s0 = -b0;
                        s1 = 0;
                        sqrDist = b0 * s0 + c;
                    }
                }
                if (NearParallelDistance.TryRecomputeCancelled3D(
                        c, sqrDist, ray1.Origin, d0, s0, ray2.Origin, d1, s1,
                        out double directSqrDist)) {
                    sqrDist = directSqrDist;
                }
            }

            Ray1Parameter = s0 / length0;
            Ray2Parameter = s1 / length1;
            Ray1Closest = ray1.Origin + Ray1Parameter * ray1.Direction;
            Ray2Closest = ray2.Origin + Ray2Parameter * ray2.Direction;

            // Account for numerical round-off errors.
            if (sqrDist < 0) {
                sqrDist = 0;
            }
            DistanceSquared = sqrDist;

            return sqrDist;
        }


    }
}
