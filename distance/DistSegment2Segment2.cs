using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
	// ported from WildMagic 5 
	// https://www.geometrictools.com/Downloads/Downloads.html

	public class DistSegment2Segment2
	{
		Segment2d segment0;
		public Segment2d Segment1
		{
			get { return segment0; }
			set { segment0 = value; DistanceSquared = -1.0; }
		}

		Segment2d segment1;
		public Segment2d Segment2
		{
			get { return segment1; }
			set { segment1 = value; DistanceSquared = -1.0; }
		}

		public double DistanceSquared = -1.0;

		public Vector2d Segment1Closest;
        public Vector2d Segment2Closest;
		public double Segment1Parameter;
		public double Segment2Parameter;


		public DistSegment2Segment2( Segment2d Segment1, Segment2d Segment2)
		{
			this.segment1 = Segment2; this.segment0 = Segment1;
		}

		static public double MinDistance(Segment2d Segment1, Segment2d Segment2)
		{
			return new DistSegment2Segment2( Segment1, Segment2 ).Get();
		}


		public DistSegment2Segment2 Compute()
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

			// (unit directions, and the extents along them)
			Vector2d d0 = NearParallelDistance.UnitDirection(segment0.Direction, out double length0), d1 = NearParallelDistance.UnitDirection(segment1.Direction, out double length1);
			double e0 = segment0.Extent * length0, e1 = segment1.Extent * length1;
			bool deg0 = (segment0.Direction.LengthSquared == 0);
			bool deg1 = (segment1.Direction.LengthSquared == 0);
			if (deg0) {
				double t1;
				DistanceSquared = new Segment2d(segment1.Center, d1, e1).DistanceSquared(segment0.Center, out t1);
				Segment1Parameter = 0;
				Segment1Closest = segment0.Center;
				Segment2Parameter = given(t1, length1, segment1);
				Segment2Closest = segment1.Center + t1 * d1;
				return DistanceSquared;
			}
			if (deg1) {
				double t0;
				DistanceSquared = new Segment2d(segment0.Center, d0, e0).DistanceSquared(segment1.Center, out t0);
				Segment1Parameter = given(t0, length0, segment0);
				Segment1Closest = segment0.Center + t0 * d0;
				Segment2Parameter = 0;
				Segment2Closest = segment1.Center;
				return DistanceSquared;
			}

            if (NearParallelDistance.TryFind2D(segment0.Center, d0, -e0, e0,
                                               segment1.Center, d1, -e1, e1,
                                               out double s0, out double s1, out double sqrDist) == false) {
                // The segments are parallel.  The average b0 term is designed to
                // ensure symmetry of the function.  That is, dist(seg0,seg1) and
                // dist(seg1,seg0) should produce the same number.
                Vector2d diff = segment0.Center - segment1.Center;
                double b0 = diff.Dot(d0);
                double b1 = -diff.Dot(d1);
                double e0pe1 = e0 + e1;
                if (e0pe1 == 0) {
                    s0 = (double)0;
                    s1 = (double)0;
                } else {
                    double sign = (d0.Dot(d1) < 0 ? (double) - 1 : (double)1);
                    double b0Avr = ((double)0.5) * (b0 - sign * b1);
                    double lambda = -b0Avr;
                    if (lambda < -e0pe1) {
                        lambda = -e0pe1;
                    } else if (lambda > e0pe1) {
                        lambda = e0pe1;
                    }

                    s1 = MathUtil.Clamp(-sign * lambda * e1 / e0pe1, -e1, e1);
                    s0 = MathUtil.Clamp(lambda + sign * s1, -e0, e0);    // (rounding)
                }
                sqrDist = (diff + s0 * d0 - s1 * d1).LengthSquared;
            }

            Segment1Parameter = given(s0, length0, segment0);
            Segment1Closest = segment0.Center + s0 * d0;
            Segment2Parameter = given(s1, length1, segment1);
            Segment2Closest = segment1.Center + s1*d1;

            DistanceSquared = sqrDist;
			return sqrDist;
		}

		// the parameter on the segment as it was given, whose direction has this length
		static double given(double s, double length, Segment2d segment)
		{
			return (length == 1) ? s : MathUtil.Clamp(s / length, -segment.Extent, segment.Extent);
		}
	}

}
