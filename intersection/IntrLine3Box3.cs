using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
	// ported from WildMagic5 
	/// <summary>
	/// The infinite line against the closed solid oriented box (the slabs |dot(x - Center, Axis_i)| &lt;= Extent_i): exact decision without a tolerance (see <see cref="IntrExactBox3"/>). A touching contact is a hit; non-finite input is an InvalidQuery.
	/// </summary>
	public class IntrLine3Box3
	{
		Line3d line;
		public Line3d Line
		{
			get { return line; }
			set { line = value; Result = IntersectionResult.NotComputed; }
		}

		Box3d box;
		public Box3d Box
		{
			get { return box; }
			set { box = value; Result = IntersectionResult.NotComputed; }
		}

		public int Quantity = 0;
		public IntersectionResult Result = IntersectionResult.NotComputed;
		public IntersectionType Type = IntersectionType.Empty;

		public bool IsSimpleIntersection {
			get { return Result == IntersectionResult.Intersects && Type == IntersectionType.Point; }
		}

		public double LineParam0, LineParam1;
		public Vector3d Point0 = Vector3d.Zero;
		public Vector3d Point1 = Vector3d.Zero;

		public IntrLine3Box3(Line3d l, Box3d b)
		{
			line = l; box = b;
		}

		public IntrLine3Box3 Compute()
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
			LineParam0 = LineParam1 = 0;
			Point0 = Point1 = Vector3d.Zero;

			Quantity = 0;      // (no exit below keeps the count of an earlier query)

			// [RMS] if either line direction is not a normalized vector, 
			//   results are garbage, so fail query
			if ( line.Direction.IsNormalized == false )  {
				Quantity = 0;
				Type = IntersectionType.Empty;
				Result = IntersectionResult.InvalidQuery;
				return false;
			}

			if (IntrExactBox3.IsFinite(ref line.Origin, ref line.Direction) == false) {
				Quantity = 0;
				Type = IntersectionType.Empty;
				Result = IntersectionResult.InvalidQuery;
				return false;
			}
			LineParam0 = -double.MaxValue;
			LineParam1 = double.MaxValue;
			DoClipping(ref LineParam0, ref LineParam1, line.Origin, line.Direction, box,
			          true, ref Quantity, ref Point0, ref Point1, ref Type);

			Result = (Type != IntersectionType.Empty) ?
				IntersectionResult.Intersects : IntersectionResult.NoIntersection;
			return (Result == IntersectionResult.Intersects);
		}




		public bool Test ()
		{
			IntrExactBox3.BoxSpec spec = IntrExactBox3.BoxSpec.Of(ref box, 0);
			return IntrExactBox3.Touches(ref spec, ref line.Origin, ref line.Direction, false, 0, false, 0);
		}




		/// <summary>
		/// The component origin + t direction, t in [t0, t1] (a bound of +-double.MaxValue means none), against the closed solid box: exact,
		/// without a tolerance (<see cref="IntrExactBox3"/>). On return t0 and t1 are the ends of the contact. False if there is none or an
		/// input is not finite. (The box is the intersection of the three slabs |dot(x - Center, Axis_i)| &lt;= Extent_i.)
		/// </summary>
		static public bool DoClipping (ref double t0, ref double t1,
		                 Vector3d origin, Vector3d direction,
		                 Box3d box, bool solid, ref int quantity, 
                         ref Vector3d point0, ref Vector3d point1,
		                 ref IntersectionType  intrType)
		{
			IntrExactBox3.BoxSpec spec = IntrExactBox3.BoxSpec.Of(ref box, 0);
			return IntrExactBox3.DoClip(ref t0, ref t1, ref origin, ref direction, ref spec, solid, ref quantity, ref point0, ref point1, ref intrType);
		}




		/// <summary> The slab clip of the WildMagic5 code with its 1e-8 slack; no longer used by this library's intersection classes (they decide exactly, see <see cref="IntrExactBox3"/>). </summary>
		static public bool Clip (double denom, double numer, ref double t0, ref double t1)
		{
			// Return value is 'true' if line segment intersects the current test
			// plane.  Otherwise 'false' is returned in which case the line segment
			// is entirely clipped.

			if (denom > (double)0)
			{
                if (numer - denom*t1 > MathUtil.ZeroTolerance)
				{
					return false;
				}
				if (numer > denom*t0)
				{
					t0 = numer/denom;
				}
				return true;
			}
			else if (denom < (double)0)
			{
                if (numer - denom*t0 > MathUtil.ZeroTolerance)
				{
					return false;
				}
				if (numer > denom*t1)
				{
					t1 = numer/denom;
				}
				return true;
			}
			else
			{
				return numer <= (double)0;
			}
		}


	}
}
