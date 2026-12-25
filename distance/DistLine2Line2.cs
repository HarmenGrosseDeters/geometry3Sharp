using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
	// ported from WildMagic 5 
	// https://www.geometrictools.com/Downloads/Downloads.html

	public class DistLine2Line2
	{
		Line2d line1;
		public Line2d Line
		{
			get { return line1; }
			set { line1 = value; DistanceSquared = -1.0; }
		}

		Line2d line2;
		public Line2d Line2
		{
			get { return line2; }
			set { line2 = value; DistanceSquared = -1.0; }
		}

		public double DistanceSquared = -1.0;

		public Vector2d Line1Closest;
        public Vector2d Line2Closest;
		public double Line1Parameter;
		public double Line2Parameter;


		public DistLine2Line2( Line2d Line1, Line2d Line2)
		{
			this.line2 = Line2; this.line1 = Line1;
		}

		static public double MinDistance(Line2d line1, Line2d line2)
		{
			return new DistLine2Line2( line1, line2 ).Get();
		}


		public DistLine2Line2 Compute()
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

            Vector2d d1 = NearParallelDistance.UnitDirection(line1.Direction, out double length1), d2 = NearParallelDistance.UnitDirection(line2.Direction, out double length2);
            if (NearParallelDistance.TryFind2D(line1.Origin, d1, double.NegativeInfinity, double.PositiveInfinity,
                                               line2.Origin, d2, double.NegativeInfinity, double.PositiveInfinity,
                                               out double s0, out double s1, out double sqrDist) == false)
            {
                Vector2d diff = line1.Origin - line2.Origin;
                if (d1 == Vector2d.Zero) {
                    // the first line is its origin (Line2d.FromPoints of two equal points)
                    s0 = (double)0;
                    s1 = diff.Dot(d2);
                    sqrDist = (diff - s1*d2).LengthSquared;
                } else {
                    // Lines are parallel, select any closest pair of points.
                    s0 = -diff.Dot(d1);
                    s1 = (double)0;
                    double cross = diff.Cross(d1);
                    sqrDist = cross * cross;
                }
            }

            Line1Parameter = s0 / length1;
            Line1Closest = line1.Origin + s0*d1;
            Line2Parameter = s1 / length2;
            Line2Closest = line2.Origin + s1*d2;

            DistanceSquared = sqrDist;
			return sqrDist;
		}
	}

}
