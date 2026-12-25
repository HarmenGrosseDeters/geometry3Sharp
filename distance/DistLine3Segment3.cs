using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
	// ported from WildMagic 5 
	// https://www.geometrictools.com/Downloads/Downloads.html

	public class DistLine3Segment3
	{
		Line3d line;
		public Line3d Line
		{
			get { return line; }
			set { line = value; DistanceSquared = -1.0; }
		}

		Segment3d segment;
		public Segment3d Segment
		{
			get { return segment; }
			set { segment = value; DistanceSquared = -1.0; }
		}

		public double DistanceSquared = -1.0;

		public Vector3d LineClosest;
		public double LineParameter;
		public Vector3d SegmentClosest;
		public double SegmentParameter;


		public DistLine3Segment3( Line3d LineIn, Segment3d SegmentIn)
		{
			this.segment = SegmentIn; this.line = LineIn;
		}

		static public double MinDistance(Line3d line, Segment3d segment)
		{
			return new DistLine3Segment3( line, segment ).Get();
		}
		static public double MinDistanceLineParam( Line3d line, Segment3d segment )
		{
			return new DistLine3Segment3( line, segment ).Compute().LineParameter;
		}


		public DistLine3Segment3 Compute()
		{
			GetSquared();
			return this;
		}

		public double Get()
		{
			return Math.Sqrt( GetSquared() );
		}


		public double GetSquared()
		{
			if (DistanceSquared >= 0)
				return DistanceSquared;

            Vector3d d0 = NearParallelDistance.UnitDirection(line.Direction, out double length0);
            Vector3d d1 = NearParallelDistance.UnitDirection(segment.Direction, out double length1);
            double extent = length1 * segment.Extent;
            Vector3d diff = line.Origin - segment.Center;
            double a01 = -d0.Dot(d1);
            double b0 = diff.Dot(d0);
            double c = diff.LengthSquared;
            double det = Math.Abs(1 - a01 * a01);
            double b1, s0, s1, sqrDist, extDet;

            if (det >= NearParallelDistance.SmallDetThreshold) {
                // The line and segment are not parallel.
                b1 = -diff.Dot(d1);
                s1 = a01 * b0 - b1;
                extDet = extent * det;

                if (s1 >= -extDet) {
                    if (s1 <= extDet) {
                        // Two interior points are closest, one on the line and one
                        // on the segment.
                        double invDet = (1) / det;
                        s0 = (a01 * b1 - b0) * invDet;
                        s1 *= invDet;
                        sqrDist = s0 * (s0 + a01 * s1 + (2) * b0) +
                            s1 * (a01 * s0 + s1 + (2) * b1) + c;
                    } else {
                        // The endpoint e1 of the segment and an interior point of
                        // the line are closest.
                        s1 = extent;
                        s0 = -(a01 * s1 + b0);
                        sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                    }
                } else {
                    // The end point e0 of the segment and an interior point of the
                    // line are closest.
                    s1 = -extent;
                    s0 = -(a01 * s1 + b0);
                    sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                }

                if (Math.Max(c, Math.Max(s0 * s0, s1 * s1)) > NearParallelDistance.CancelFactor * sqrDist) {
                    if (NearParallelDistance.TryFind3D(
                        line.Origin, d0, double.NegativeInfinity, double.PositiveInfinity,
                        segment.Center, d1, -extent, extent,
                            out double gteS0, out double gteS1, out double gteSqrDist)) {
                        s0 = gteS0; s1 = gteS1; sqrDist = gteSqrDist;
                    } else if (NearParallelDistance.TryRecomputeCancelled3D(      // (a segment that is a point has no direction)
                            c, sqrDist, line.Origin, d0, s0, segment.Center, d1, s1, out double pointSqrDist)) {
                        sqrDist = pointSqrDist;
                    }
                }
            } else if (NearParallelDistance.TryFind3D(
                           line.Origin, d0, double.NegativeInfinity, double.PositiveInfinity,
                           segment.Center, d1, -extent, extent,
                           out s0, out s1, out sqrDist)) {
                // Small angle (det < SmallDetThreshold) but not parallel: solved after GTE (R65).
            } else {
                // The line and segment are parallel.  Choose the closest pair so that
                // one point is at segment center.
                s1 = 0;
                s0 = -b0;
                sqrDist = b0 * s0 + c;
                if (NearParallelDistance.TryRecomputeCancelled3D(
                        c, sqrDist, line.Origin, d0, s0, segment.Center, d1, s1,
                        out double directSqrDist)) {
                    sqrDist = directSqrDist;
                }
            }

            LineParameter = s0 / length0;
            SegmentParameter = (length1 == 1) ? s1 : MathUtil.Clamp(s1 / length1, -segment.Extent, segment.Extent);
            LineClosest = line.Origin + LineParameter * line.Direction;
            SegmentClosest = segment.Center + SegmentParameter * segment.Direction;

            // Account for numerical round-off errors.
            if (sqrDist < 0) {
                sqrDist = 0;
            }

            DistanceSquared = sqrDist;
			return sqrDist;
		}
	}

}
