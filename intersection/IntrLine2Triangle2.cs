using System;

namespace g3 
{
	/// <summary>
	/// Intersection of a line and a triangle (originally ported from WildMagic5). The decision is exact: Empty, Point (the
	/// line touches the closed triangle in one corner) or Segment (a positive length), with exact orientation tests and no
	/// tolerance, the same at every 2^k scale. The line is the line through Origin along Direction exactly as given. Corners are returned exactly, the crossing of the line with an edge in floating point (its
	/// Quantity and Type are exact). Non-finite input is an InvalidQuery. A degenerate triangle (collinear corners) takes
	/// the old tolerance route (1e-8), as do the static helpers TriangleLineRelations and GetInterval.
	/// </summary>
	public class IntrLine2Triangle2
	{
		Line2d line;
		public Line2d Line
		{
			get { return line; }
			set { line = value; Result = IntersectionResult.NotComputed; }
		}

		Triangle2d triangle;
		public Triangle2d Triangle
		{
			get { return triangle; }
			set { triangle = value; Result = IntersectionResult.NotComputed; }
		}

		public int Quantity = 0;
		public IntersectionResult Result = IntersectionResult.NotComputed;
		public IntersectionType Type = IntersectionType.Empty;

		public bool IsSimpleIntersection {
			get { return Result == IntersectionResult.Intersects && Type == IntersectionType.Point; }
		}


		public Vector2d Point0;
		public Vector2d Point1;
		public double Param0;
		public double Param1;


		public IntrLine2Triangle2(Line2d l, Triangle2d t)
		{
			line = l; triangle = t;
		}


		public IntrLine2Triangle2 Compute()
		{
			Find();
			return this;
		}


		public bool Find()
		{
			if (Result != IntersectionResult.NotComputed)
				return (Result == IntersectionResult.Intersects);
			// (no output of an earlier query of this instance stays, also where this one finds nothing or is invalid)
			Quantity = 0;
			Point0 = Point1 = Vector2d.Zero;
			Param0 = Param1 = 0;

			Quantity = 0;      // (no exit below keeps the count of an earlier query)

			// [RMS] if either line direction is not a normalized vector, 
			//   results are garbage, so fail query
			if ( line.Direction.IsNormalized == false )  {
				Quantity = 0;
				Type = IntersectionType.Empty;
				Result = IntersectionResult.InvalidQuery;
				return false;
			}

			if (find_exact() == false) {
				Quantity = 0;
				Type = IntersectionType.Empty;
				Result = IntersectionResult.InvalidQuery;
				return false;
			}

			Result = (Type != IntersectionType.Empty) ?
				IntersectionResult.Intersects : IntersectionResult.NoIntersection;
			return (Result == IntersectionResult.Intersects);
		}



		// the exact decision: the line through Origin and its second point against the closed triangle. false for
		// non-finite input. A degenerate triangle (collinear corners) takes the old tolerance route.
		bool find_exact()
		{
			Vector2d o = line.Origin;
			if (IntrExact2d.IsFinite(o) == false || IntrExact2d.IsFinite(triangle.V0) == false
			    || IntrExact2d.IsFinite(triangle.V1) == false || IntrExact2d.IsFinite(triangle.V2) == false)
				return false;
			IntrExact2d.LineRef ln = IntrExact2d.LineRef.FromDirection(o, line.Direction);
			IntrExact2d.Cand entry, exit;
			int r = IntrExact2d.Interval(ref ln, ref triangle, out entry, out exit);
			if (r < 0) {
				find_tolerant();
				return true;
			}
			if (r == 0) {
				Quantity = 0;
				Type = IntersectionType.Empty;
				return true;
			}
			Point0 = IntrExact2d.PointOf(entry, ref triangle, ref ln);
			Param0 = IntrExact2d.ParameterAlong(o, line.Direction, Point0);
			if (entry.Crossing == exit.Crossing && entry.Index == exit.Index) {
				Quantity = 1;
				Type = IntersectionType.Point;
			} else {
				Point1 = IntrExact2d.PointOf(exit, ref triangle, ref ln);
				Param1 = IntrExact2d.ParameterAlong(o, line.Direction, Point1);
				Quantity = 2;
				Type = IntersectionType.Segment;
			}
			return true;
		}

		// the old route with the 1e-8 tolerance, for a degenerate triangle
		void find_tolerant()
		{
			Vector3d dist = Vector3d.Zero;
			Vector3i sign = Vector3i.Zero;
			int positive = 0, negative = 0, zero = 0;
			TriangleLineRelations(line.Origin, line.Direction, triangle,
			              ref dist, ref sign, ref positive, ref negative, ref zero);

			if (positive == 3 || negative == 3) {
				// No intersections.
				Quantity = 0;
				Type = IntersectionType.Empty;
			} else {
				Vector2d param = Vector2d.Zero;
				GetInterval(line.Origin, line.Direction, triangle, dist, sign, ref param);

				Intersector1 intr = new Intersector1(param[0], param[1], -double.MaxValue, +double.MaxValue);
				intr.Find();

				Quantity = intr.NumIntersections;
				// two edges crossed in the same point, rounded apart: a point
				if (Quantity == 2 && param[1] - param[0] <= 16 * MathUtil.Epsilon * size_of_query())
					Quantity = 1;
				if (Quantity == 2) {
					// Segment intersection.
					Type = IntersectionType.Segment;
					Param0 = intr.GetIntersection(0);
					Point0 = line.Origin + Param0*line.Direction;
					Param1 = intr.GetIntersection(1);
					Point1 = line.Origin + Param1*line.Direction;
				} else if (Quantity == 1) {
					// Point intersection.
					Type = IntersectionType.Point;
					Param0 = intr.GetIntersection(0);
					Point0 = line.Origin + Param0*line.Direction;
				} else {
					// No intersections.
					Type = IntersectionType.Empty;
				}
			}

		}


		double size_of_query()
		{
			double size = Math.Max(Math.Abs(line.Origin.x), Math.Abs(line.Origin.y));
			for (int i = 0; i < 3; ++i)
				size = Math.Max(size, Math.Max(Math.Abs(triangle[i].x), Math.Abs(triangle[i].y)));
			return size;
		}


		public static void TriangleLineRelations (
			Vector2d origin, Vector2d direction,
			Triangle2d tri, ref Vector3d dist, ref Vector3i sign,
			ref int positive, ref int negative, ref int zero)
		{
			positive = 0;
			negative = 0;
			zero = 0;
			for (int i = 0; i < 3; ++i) {
				Vector2d diff = tri[i] - origin;
				dist[i] = diff.DotPerp(direction);
				if (dist[i] > MathUtil.ZeroTolerance)
				{
					sign[i] = 1;
					++positive;
				}
				else if (dist[i] < -MathUtil.ZeroTolerance)
				{
					sign[i] = -1;
					++negative;
				}
				else
				{
					dist[i] = 0.0;
					sign[i] = 0;
					++zero;
				}
			}
		}



		public static void GetInterval (Vector2d origin, Vector2d direction, Triangle2d tri,
		                  Vector3d dist, Vector3i sign, ref Vector2d param)
		{
			// Project triangle onto line.
			Vector3d proj = Vector3d.Zero;
			int i;
			for (i = 0; i < 3; ++i) {
				Vector2d diff = tri[i] - origin;
				proj[i] = direction.Dot(diff);
			}

			// Compute transverse intersections of triangle edges with line.
			double numer, denom;
			int i0, i1, i2;
			int quantity = 0;
			for (i0 = 2, i1 = 0; i1 < 3; i0 = i1++) {
				if (sign[i0]*sign[i1] < 0) {
					if ( quantity >= 2 )
						throw new Exception("IntrLine2Triangle2.GetInterval: too many intersections!");
					numer = dist[i0]*proj[i1] - dist[i1]*proj[i0];
					denom = dist[i0] - dist[i1];
					param[quantity++] = numer/denom;
				}
			}

			// Check for grazing contact.
			if (quantity < 2) {
				for (i0 = 1, i1 = 2, i2 = 0; i2 < 3; i0 = i1, i1 = i2++) {
					if (sign[i2] == 0) {
						if (quantity >= 2) {
							// degenerate triangle lying on the line, extend the interval to contain all vertices
							double lo = Math.Min(param[0], param[1]), hi = Math.Max(param[0], param[1]);
							param[0] = Math.Min(lo, proj[i2]);
							param[1] = Math.Max(hi, proj[i2]);
						} else
							param[quantity++] = proj[i2];
					}
				}
			}

			// Sort.
			if ( quantity < 1 )
				throw new Exception("IntrLine2Triangle2.GetInterval: need at least one intersection");
			if (quantity == 2)
			{
				if (param[0] > param[1])
				{
					double save = param[0];
					param[0] = param[1];
					param[1] = save;
				}
			}
			else
			{
				param[1] = param[0];
			}
		}


	}
}
