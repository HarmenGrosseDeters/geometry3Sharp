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
			segment = SegmentIn; this.line = LineIn;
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

            Vector2d d0 = NearParallelDistance.UnitDirection(line.Direction, out double length0), d1 = NearParallelDistance.UnitDirection(segment.Direction, out double length1);
            double e1 = segment.Extent * length1;
            // (false for a segment of length 0, which is its point)
            if (NearParallelDistance.TryFind2D(line.Origin, d0, double.NegativeInfinity, double.PositiveInfinity,
                                               segment.Center, d1, -e1, e1,
                                               out double s0, out double s1, out double sqrDist) == false) {
                Vector2d diff = line.Origin - segment.Center;
                if (d0 == Vector2d.Zero) {
                    // the line is its origin (Line2d.FromPoints of two equal points)
                    s0 = (double)0;
                    s1 = MathUtil.Clamp(diff.Dot(d1), -e1, e1);
                    sqrDist = (diff - s1 * d1).LengthSquared;
                } else {
                    // The line and segment are parallel.  Choose the closest pair so that
                    // one point is at segment origin.
                    s1 = (double)0;
                    s0 = -diff.Dot(d0);
                    double cross = diff.Cross(d0);
                    sqrDist = cross * cross;
                }
            }

            LineParameter = s0 / length0;
            LineClosest = line.Origin + s0 * d0;
            SegmentParameter = (length1 == 1) ? s1 : MathUtil.Clamp(s1 / length1, -segment.Extent, segment.Extent);
		    SegmentClosest = segment.Center + s1 * d1;

            DistanceSquared = sqrDist;
			return sqrDist;
		}
	}

}
