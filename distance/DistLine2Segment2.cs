using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
	// ported from WildMagic 5 
	// https://www.geometrictools.com/Downloads/Downloads.html

	public class DistLine2Segment2
	{
		Line2d line;
		public Line2d Line
		{
			get { return line; }
			set { line = value; DistanceSquared = -1.0; }
		}

		Segment2d segment;
		public Segment2d Segment
		{
			get { return segment; }
			set { segment = value; DistanceSquared = -1.0; }
		}

		public double DistanceSquared = -1.0;

		public Vector2d LineClosest;
		public double LineParameter;
		public Vector2d SegmentClosest;
		public double SegmentParameter;


		public DistLine2Segment2( Line2d LineIn, Segment2d SegmentIn )
		{
			this.segment = SegmentIn; this.line = LineIn;
		}

		static public double MinDistance(Line2d line, Segment2d segment)
		{
			return new DistLine2Segment2( line, segment ).Get();
		}


		public DistLine2Segment2 Compute()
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

            Vector2d diff = line.Origin - segment.Center;
            double a01 = -line.Direction.Dot(segment.Direction);
            double b0 = diff.Dot(line.Direction);
            double c = diff.LengthSquared;
            double det = Math.Abs((double)1 - a01 * a01);
            double b1, s0, s1, sqrDist, extDet;

            if (segment.Direction == Vector2d.Zero) {
                // a segment of length 0 is its point
                s1 = 0;
                s0 = -b0;
                double cross = diff.Cross(line.Direction);
                sqrDist = cross * cross;
            } else if (det >= MathUtil.ZeroTolerance) {
                // The line and segment are not parallel.
                bool crossing = false;
                b1 = -diff.Dot(segment.Direction);
                s1 = a01 * b0 - b1;
                extDet = segment.Extent * det;

                if (s1 >= -extDet) {
                    if (s1 <= extDet) {
                        // Two interior points are closest, one on the line and one
                        // on the segment.
                        double invDet = ((double)1) / det;
                        s0 = (a01 * b1 - b0) * invDet;
                        s1 *= invDet;
                        sqrDist = (double)0;
                        crossing = true;
                    } else {
                        // The endpoint e1 of the segment and an interior point of
                        // the line are closest.
                        s1 = segment.Extent;
                        s0 = -(a01 * s1 + b0);
                        sqrDist = -s0 * s0 + s1 * (s1 + ((double)2) * b1) + c;
                    }
                } else {
                    // The endpoint e0 of the segment and an interior point of the
                    // line are closest.
                    s1 = -segment.Extent;
                    s0 = -(a01 * s1 + b0);
                    sqrDist = -s0 * s0 + s1 * (s1 + ((double)2) * b1) + c;
                }
                // The terms of the quadratic form above cancel if the distance is small against c (also below 0)
                if (crossing == false && c > NearParallelDistance.CancelFactor * sqrDist)
                    sqrDist = (diff + s0 * line.Direction - s1 * segment.Direction).LengthSquared;
            } else if (NearParallelDistance.TryFind(
                           new Vector3d(line.Origin.x, line.Origin.y, 0), new Vector3d(line.Direction.x, line.Direction.y, 0), double.NegativeInfinity, double.PositiveInfinity,
                           new Vector3d(segment.Center.x, segment.Center.y, 0), new Vector3d(segment.Direction.x, segment.Direction.y, 0), -segment.Extent, segment.Extent,
                           true, out s0, out s1, out sqrDist)) {
                // Nearly parallel (an angle below about 1e-4) but not parallel (as DistLine2Line2, DistSegment2Segment2).
            } else {
                // The line and segment are parallel.  Choose the closest pair so that
                // one point is at segment origin.
                s1 = (double)0;
                s0 = -b0;
                sqrDist = b0 * s0 + c;
                // far from the line's origin the two terms cancel: the cross product does not
                if (c > NearParallelDistance.CancelFactor * sqrDist) {
                    double cross = diff.Cross(line.Direction);
                    sqrDist = cross * cross;
                }
            }

            LineParameter = s0;
            LineClosest = line.Origin + s0 * line.Direction;
            SegmentParameter = s1;
		    SegmentClosest = segment.Center + s1 * segment.Direction;

            // Account for numerical round-off errors
            if (sqrDist < (double)0) 
                sqrDist = (double)0;

            DistanceSquared = sqrDist;
			return sqrDist;
		}
	}

}
