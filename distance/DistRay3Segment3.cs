using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Distance between ray and segment
    /// ported from WildMagic5
    /// </summary>
    public class DistRay3Segment3
    {
        Ray3d ray;
        public Ray3d Ray
        {
            get { return ray; }
            set { ray = value; DistanceSquared = -1.0; }
        }

        Segment3d segment;
        public Segment3d Segment
        {
            get { return segment; }
            set { segment = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;
    
        public Vector3d RayClosest;
        public double RayParameter;
        public Vector3d SegmentClosest;
        public double SegmentParameter;


        public DistRay3Segment3(Ray3d rayIn, Segment3d segmentIn)
        {
            this.ray = rayIn; this.segment = segmentIn;
        }


        static public double MinDistance(Ray3d r, Segment3d s) {
            double rayt, segt;
            double dsqr = SquaredDistance(ref r, ref s, out rayt, out segt);
            return Math.Sqrt(dsqr);
        }
        static public double MinDistanceSegmentParam(Ray3d r, Segment3d s) {
            double rayt, segt;
            /*double dsqr = */SquaredDistance(ref r, ref s, out rayt, out segt);
            return segt;
        }


        public DistRay3Segment3 Compute() {
            GetSquared();
            return this;
        }

        public double Get() {
            return Math.Sqrt(GetSquared());
        }

        public double GetSquared()
        {
            if (DistanceSquared >= 0)
                return DistanceSquared;

            DistanceSquared = SquaredDistance(ref ray, ref segment, out RayParameter, out SegmentParameter);
            RayClosest = ray.Origin + RayParameter * ray.Direction;
            SegmentClosest = segment.Center + SegmentParameter * segment.Direction;
            return DistanceSquared;
        }






        /// <summary>
        /// compute w/o allocating temporaries/etc
        /// If the segment runs parallel to the ray, rayT is the smallest one with the least distance.
        /// </summary>
        public static double SquaredDistance(ref Ray3d ray, ref Segment3d segment, 
            out double rayT, out double segT)
        {
            Vector3d d0 = NearParallelDistance.UnitDirection(ray.Direction, out double length0);
            Vector3d d1 = NearParallelDistance.UnitDirection(segment.Direction, out double length1);
            double extent = length1 * segment.Extent;
            Vector3d diff = ray.Origin - segment.Center;
            double a01 = -d0.Dot(d1);
            double b0 = diff.Dot(d0);
            double b1 = -diff.Dot(d1);
            double c = diff.LengthSquared;
            double det = Math.Abs(1 - a01 * a01);
            double s0, s1, sqrDist, extDet;

            if (det >= NearParallelDistance.SmallDetThreshold) {
                // The Ray and Segment are not parallel.
                s0 = a01 * b1 - b0;
                s1 = a01 * b0 - b1;
                extDet = extent * det;

                if (s0 >= 0) {
                    if (s1 >= -extDet) {
                        if (s1 <= extDet)  // region 0
                        {
                            // Minimum at interior points of Ray and Segment.
                            double invDet = (1) / det;
                            s0 *= invDet;
                            s1 *= invDet;
                            sqrDist = s0 * (s0 + a01 * s1 + (2) * b0) +
                                s1 * (a01 * s0 + s1 + (2) * b1) + c;
                        } else  // region 1
                          {
                            s1 = extent;
                            s0 = -(a01 * s1 + b0);
                            if (s0 > 0) {
                                sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                            } else {
                                s0 = 0;
                                sqrDist = s1 * (s1 + (2) * b1) + c;
                            }
                        }
                    } else  // region 5
                      {
                        s1 = -extent;
                        s0 = -(a01 * s1 + b0);
                        if (s0 > 0) {
                            sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                        } else {
                            s0 = 0;
                            sqrDist = s1 * (s1 + (2) * b1) + c;
                        }
                    }
                } else {
                    if (s1 <= -extDet)  // region 4
                    {
                        s0 = -(-a01 * extent + b0);
                        if (s0 > 0) {
                            s1 = -extent;
                            sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                        } else {
                            s0 = 0;
                            s1 = -b1;
                            if (s1 < -extent) {
                                s1 = -extent;
                            } else if (s1 > extent) {
                                s1 = extent;
                            }
                            sqrDist = s1 * (s1 + (2) * b1) + c;
                        }
                    } else if (s1 <= extDet)  // region 3
                      {
                        s0 = 0;
                        s1 = -b1;
                        if (s1 < -extent) {
                            s1 = -extent;
                        } else if (s1 > extent) {
                            s1 = extent;
                        }
                        sqrDist = s1 * (s1 + (2) * b1) + c;
                    } else  // region 2
                      {
                        s0 = -(a01 * extent + b0);
                        if (s0 > 0) {
                            s1 = extent;
                            sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                        } else {
                            s0 = 0;
                            s1 = -b1;
                            if (s1 < -extent) {
                                s1 = -extent;
                            } else if (s1 > extent) {
                                s1 = extent;
                            }
                            sqrDist = s1 * (s1 + (2) * b1) + c;
                        }
                    }
                }

                if (Math.Max(c, Math.Max(s0 * s0, s1 * s1)) > NearParallelDistance.CancelFactor * sqrDist) {
                    if (NearParallelDistance.TryFind3D(
                        ray.Origin, d0, 0, double.PositiveInfinity,
                        segment.Center, d1, -extent, extent,
                            out double gteS0, out double gteS1, out double gteSqrDist)) {
                        s0 = gteS0; s1 = gteS1; sqrDist = gteSqrDist;
                    } else if (NearParallelDistance.TryRecomputeCancelled3D(      // (a segment that is a point has no direction)
                            c, sqrDist, ray.Origin, d0, s0, segment.Center, d1, s1, out double pointSqrDist)) {
                        sqrDist = pointSqrDist;
                    }
                }
            } else if (NearParallelDistance.TryFind3D(
                           ray.Origin, d0, 0, double.PositiveInfinity,
                           segment.Center, d1, -extent, extent,
                           out s0, out s1, out sqrDist)) {
                // Small angle (det < SmallDetThreshold) but not parallel: solved after GTE (R65).
            } else {
                // Ray and Segment are parallel: many pairs of points have the same distance. Take the one the ray reaches first,
                // so the end of the segment that comes first along the ray (a01 > 0: opposite directions).
                s1 = (a01 > 0) ? extent : -extent;

                s0 = -(a01 * s1 + b0);
                if (s0 > 0) {
                    sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                } else {
                    // That end is behind the origin: the point next to the origin, or the other end if all is behind.
                    s0 = 0;
                    s1 = MathUtil.Clamp(-b1, -extent, extent);
                    sqrDist = s1 * (s1 + (2) * b1) + c;
                }
                if (NearParallelDistance.TryRecomputeCancelled3D(
                        c, sqrDist, ray.Origin, d0, s0, segment.Center, d1, s1,
                        out double directSqrDist)) {
                    sqrDist = directSqrDist;
                }
            }

            rayT = s0 / length0;
            segT = (length1 == 1) ? s1 : MathUtil.Clamp(s1 / length1, -segment.Extent, segment.Extent);

            // Account for numerical round-off errors.
            if (sqrDist < 0) 
                sqrDist = 0;
            return sqrDist;
        }



    }
}
