using System;
using System.Collections.Generic;

namespace g3
{
	/// <summary>
	/// Minimalist implicit function interface
	/// </summary>
    public interface ImplicitFunction3d
    {
        double Value(ref Vector3d pt);
    }


	/// <summary>
	/// Bounded implicit function has a bounding box within which
	/// the "interesting" part of the function is contained 
	/// (eg the surface)
	/// </summary>
	public interface BoundedImplicitFunction3d : ImplicitFunction3d
	{
		AxisAlignedBox3d Bounds();
	}


	/// <summary>
	/// Implicit sphere, where zero isocontour is at Radius
	/// </summary>
	public class ImplicitSphere3d : BoundedImplicitFunction3d
    {
		public Vector3d Origin;
		public double Radius;

        public double Value(ref Vector3d pt)
        {
			return pt.Distance(ref Origin) - Radius;
        }

		public AxisAlignedBox3d Bounds()
		{
			return new AxisAlignedBox3d(Origin, Radius);
		}
    }


	/// <summary>
	/// Implicit half-space. "Inside" is opposite of Normal direction.
	/// The surface is an unbounded plane, so <see cref="Bounds"/> is <see cref="AxisAlignedBox3d.Infinite"/>: an
	/// intersection with, or difference from, a bounded operand has that operand's bounds; a union with a half-space
	/// is unbounded, contour it over a box of your own.
	/// </summary>
	public class ImplicitHalfSpace3d : BoundedImplicitFunction3d
	{
		public Vector3d Origin;
		public Vector3d Normal;

		public double Value(ref Vector3d pt)
		{
			return (pt - Origin).Dot(Normal);
		}

		public AxisAlignedBox3d Bounds()
		{
			return AxisAlignedBox3d.Infinite;
		}
	}



	/// <summary>
	/// Implicit axis-aligned box
	/// </summary>
	public class ImplicitAxisAlignedBox3d : BoundedImplicitFunction3d
	{
		public AxisAlignedBox3d AABox;

		public double Value(ref Vector3d pt)
		{
			return AABox.SignedDistance(pt);
		}

		public AxisAlignedBox3d Bounds()
		{
			return AABox;
		}
	}



	/// <summary>
	/// Implicit oriented box
	/// </summary>
	public class ImplicitBox3d : BoundedImplicitFunction3d
	{
		Box3d box;
		AxisAlignedBox3d local_aabb;
		AxisAlignedBox3d bounds_aabb;
		public Box3d Box {
			get { return box; }
			set {
				box = value;
				local_aabb = new AxisAlignedBox3d(
					-Box.Extent.x, -Box.Extent.y, -Box.Extent.z,
					Box.Extent.x, Box.Extent.y, Box.Extent.z);
				bounds_aabb = box.ToAABB();
			}
		}


		public double Value(ref Vector3d pt)
		{
			double dx = (pt - Box.Center).Dot(Box.AxisX);
			double dy = (pt - Box.Center).Dot(Box.AxisY);
			double dz = (pt - Box.Center).Dot(Box.AxisZ);
			return local_aabb.SignedDistance(new Vector3d(dx, dy, dz));
		}

		public AxisAlignedBox3d Bounds()
		{
			return bounds_aabb;
		}
	}



	/// <summary>
	/// Implicit tube around line segment
	/// </summary>
	public class ImplicitLine3d : BoundedImplicitFunction3d
	{
		public Segment3d Segment;
		public double Radius;

		public double Value(ref Vector3d pt)
		{
			double d = Math.Sqrt(Segment.DistanceSquared(pt));
			return d - Radius;
		}

		public AxisAlignedBox3d Bounds()
		{
			Vector3d o = Radius * Vector3d.One, p0 = Segment.P0, p1 = Segment.P1;
			AxisAlignedBox3d box = new AxisAlignedBox3d(p0 - o, p0 + o);
			box.Contain(p1 - o);
			box.Contain(p1 + o);
			return box;
		}
	}




	/// <summary>
	/// Offset the zero-isocontour of an implicit function.
	/// Assumes that negative is inside, if not, reverse offset.
	/// </summary>
	public class ImplicitOffset3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public double Offset;

		public double Value(ref Vector3d pt)
		{
			return A.Value(ref pt) - Offset;
		}

		public AxisAlignedBox3d Bounds()
		{
			AxisAlignedBox3d box = A.Bounds();
			box.Expand(Offset);
			return box;
		}
	}



    /// <summary>
    /// remaps values so that values within given interval are negative,
    /// and values outside this interval are positive. So, for a distance
    /// field, this converts single isocontour into two nested isocontours
    /// with zeros at interval a and b, with 'inside' in interval
    /// </summary>
    public class ImplicitShell3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public Interval1d Inside;

        public double Value(ref Vector3d pt)
        {
            double f = A.Value(ref pt);
            if (f < Inside.a)
                f = Inside.a - f;
            else if (f > Inside.b)
                f = f - Inside.b;
            else f = -Math.Min(Math.Abs(f - Inside.a), Math.Abs(f - Inside.b));
            return f;
        }

        public AxisAlignedBox3d Bounds()
        {
            AxisAlignedBox3d box = A.Bounds();
            box.Expand(Math.Max(0, Inside.b));
            return box;
        }
    }




    /// <summary>
    /// Boolean Union of two implicit functions, A OR B.
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class ImplicitUnion3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public BoundedImplicitFunction3d B;

		public double Value(ref Vector3d pt)
		{
			return Math.Min(A.Value(ref pt), B.Value(ref pt));
		}

		public AxisAlignedBox3d Bounds()
		{
			var box = A.Bounds();
			box.Contain(B.Bounds());
			return box;
		}
	}



	/// <summary>
	/// Boolean Intersection of two implicit functions, A AND B
	/// Assumption is that both have surface at zero isocontour and 
	/// negative is inside.
	/// </summary>
	public class ImplicitIntersection3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public BoundedImplicitFunction3d B;

		public double Value(ref Vector3d pt)
		{
			return Math.Max(A.Value(ref pt), B.Value(ref pt));
		}

		public AxisAlignedBox3d Bounds()
		{
			return A.Bounds().Intersect(B.Bounds());
		}
	}



	/// <summary>
	/// Boolean Difference/Subtraction of two implicit functions A-B = A AND (NOT B)
	/// Assumption is that both have surface at zero isocontour and 
	/// negative is inside.
	/// </summary>
	public class ImplicitDifference3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public BoundedImplicitFunction3d B;

		public double Value(ref Vector3d pt)
		{
			return Math.Max(A.Value(ref pt), -B.Value(ref pt));
		}

		public AxisAlignedBox3d Bounds()
		{
			// [TODO] can actually subtract B.Bounds() here...
			return A.Bounds();
		}
	}




	/// <summary>
	/// Boolean Union of N implicit functions, A OR B.
	/// Assumption is that both have surface at zero isocontour and 
	/// negative is inside.
	/// </summary>
	public class ImplicitNaryUnion3d : BoundedImplicitFunction3d
	{
		public List<BoundedImplicitFunction3d> Children;

		public double Value(ref Vector3d pt)
		{
			double f = Children[0].Value(ref pt);
			int N = Children.Count;
			for (int k = 1; k < N; ++k)
				f = Math.Min(f, Children[k].Value(ref pt));
			return f;
		}

		public AxisAlignedBox3d Bounds()
		{
			var box = Children[0].Bounds();
			int N = Children.Count;
			for (int k = 1; k < N; ++k)
				box.Contain(Children[k].Bounds());
			return box;
		}
	}




    /// <summary>
    /// Boolean Intersection of N implicit functions, A AND B.
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class ImplicitNaryIntersection3d : BoundedImplicitFunction3d
    {
        public List<BoundedImplicitFunction3d> Children;

        public double Value(ref Vector3d pt)
        {
            double f = Children[0].Value(ref pt);
            int N = Children.Count;
            for (int k = 1; k < N; ++k)
                f = Math.Max(f, Children[k].Value(ref pt));
            return f;
        }

        public AxisAlignedBox3d Bounds()
        {
            var box = Children[0].Bounds();
            int N = Children.Count;
            for (int k = 1; k < N; ++k) {
                box = box.Intersect(Children[k].Bounds());
            }
            return box;
        }
    }





    /// <summary>
    /// Boolean Difference of N implicit functions, A - Union(B1..BN)
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class ImplicitNaryDifference3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public List<BoundedImplicitFunction3d> BSet;

		public double Value(ref Vector3d pt)
		{
			double fA = A.Value(ref pt);
			int N = BSet.Count;
			if (N == 0)
				return fA;
			double fB = BSet[0].Value(ref pt);
			for (int k = 1; k < N; ++k)
				fB = Math.Min(fB, BSet[k].Value(ref pt));
			return Math.Max(fA, -fB);
		}

		public AxisAlignedBox3d Bounds()
		{
			// [TODO] could actually subtract other bounds here...
			return A.Bounds();
		}
	}




    /// <summary>
    /// The R-functions of the smooth boolean operators. Where one value is many times the other (eg the huge value a
    /// grid returns outside its box) the textbook sum of the values and the square root cancels to zero and loses the
    /// smaller operand; there an equivalent quotient is used.
    /// </summary>
    static class ImplicitRFunctions
    {
        const double mul = 1.0 / 1.5;
        const double dominates = 1.0 / (1 << 24);

        public static double Union(double a, double b)
        {
            double big = b, small = a;
            if (Math.Abs(a) > Math.Abs(b)) {
                big = a; small = b;
            }
            if (big > 0 && Math.Abs(small) < big * dominates) {
                double t = small / big;
                return 2.0 * small / (t + 1.0 + Math.Sqrt(t * t - t + 1.0));
            }
            return mul * (a + b - Math.Sqrt(a * a + b * b - a * b));
        }

        public static double Intersection(double a, double b) {
            return -Union(-a, -b);
        }

        public static bool IsUnbounded(in AxisAlignedBox3d box) {
            return box.Min.x <= double.MinValue || box.Min.y <= double.MinValue || box.Min.z <= double.MinValue
                || box.Max.x >= double.MaxValue || box.Max.y >= double.MaxValue || box.Max.z >= double.MaxValue;
        }
    }



    /// <summary>
    /// Continuous R-Function Boolean Union of two implicit functions, A OR B.
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside. The zero isocontour is that of <see cref="ImplicitUnion3d"/>.
    /// </summary>
    public class ImplicitSmoothUnion3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public BoundedImplicitFunction3d B;

        public double Value(ref Vector3d pt) {
            double fA = A.Value(ref pt);
            double fB = B.Value(ref pt);
            return ImplicitRFunctions.Union(fA, fB);
        }

        public AxisAlignedBox3d Bounds() {
            var box = A.Bounds();
            box.Contain(B.Bounds());
            return box;
        }
    }



    /// <summary>
    /// Continuous R-Function Boolean Intersection of two implicit functions, A AND B
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class ImplicitSmoothIntersection3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public BoundedImplicitFunction3d B;

        public double Value(ref Vector3d pt) {
            double fA = A.Value(ref pt);
            double fB = B.Value(ref pt);
            return ImplicitRFunctions.Intersection(fA, fB);
        }

        /// <summary>The union of the operand bounds; if that is unbounded (a half-space), their intersection.</summary>
        public AxisAlignedBox3d Bounds() {
            var a = A.Bounds();
            var b = B.Bounds();
            var box = a;
            box.Contain(b);
            return ImplicitRFunctions.IsUnbounded(box) ? a.Intersect(b) : box;
        }
    }




    /// <summary>
    /// Continuous R-Function Boolean Difference of two implicit functions, A-B = A AND (NOT B)
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class ImplicitSmoothDifference3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public BoundedImplicitFunction3d B;

        public double Value(ref Vector3d pt) {
            double fA = A.Value(ref pt);
            double fB = -B.Value(ref pt);
            return ImplicitRFunctions.Intersection(fA, fB);
        }

        /// <summary>The union of the operand bounds; if that is unbounded (a half-space), the bounds of A.</summary>
        public AxisAlignedBox3d Bounds() {
            var a = A.Bounds();
            var box = a;
            box.Contain(B.Bounds());
            return ImplicitRFunctions.IsUnbounded(box) ? a : box;
        }
    }




    /// <summary>
    /// Blend of two implicit surfaces. Assumes surface is at zero iscontour.
    /// Uses Pasko blend from http://www.hyperfun.org/F-rep.pdf
    /// <para><see cref="Bounds"/> contains the surface and the inside if the values of A and B are at least the
    /// distance to their bounds outside of them (eg signed distances).</para>
    /// </summary>
    public class ImplicitBlend3d : BoundedImplicitFunction3d
	{
		public BoundedImplicitFunction3d A;
		public BoundedImplicitFunction3d B;


        /// <summary>Weight on implicit A</summary>
        public double WeightA {
            get { return weightA; }
            set { weightA = MathUtil.Clamp(value, 0.00001, 100000); }
        }
        double weightA = 0.01;

        /// <summary>Weight on implicit B</summary>
        public double WeightB {
            get { return weightB; }
            set { weightB = MathUtil.Clamp(value, 0.00001, 100000); }
        }
        double weightB = 0.01;

        /// <summary>Blending power</summary>
        public double Blend {
			get { return blend; }
			set { blend = MathUtil.Clamp(value, 0.0, 100000); }
		}
		double blend = 2.0;


		/// <summary>The bounds grow by at least this fraction of the longest side of the operand bounds, and by more
		/// where the blend can reach further.</summary>
        public double ExpandBounds = 0.25;


		public double Value(ref Vector3d pt)
		{
			double fA = A.Value(ref pt);
			double fB = B.Value(ref pt);
			double sqr_sum = fA*fA + fB*fB;
            if (sqr_sum > 1e12)
                return Math.Min(fA, fB);
            double wa = fA/weightA, wb = fB/weightB;
            double b = blend / (1.0 + wa*wa + wb*wb);
            //double a = 0.5;
            //return (1.0/(1.0+a)) * (fA + fB - Math.Sqrt(fA*fA + fB*fB - 2*a*fA*fB)) - b;
            return 0.666666 * (fA + fB - Math.Sqrt(sqr_sum - fA*fB)) - b;
		}

		// The value is c*R(a,b) - blend/(1 + (a/wa)^2 + (b/wb)^2) with c = 0.666666 and, outside of both operands
		// (d = min(a,b) > 0), c*R >= c*d and the denominator >= 1 + d^2 (1/wa^2 + 1/wb^2). So no point with
		// d above the root of c d (1 + k d^2) = blend is inside; both terms bound that root.
		double MaxBlendReach()
		{
			const double c = 0.666666;
			double k = 1.0 / (weightA * weightA) + 1.0 / (weightB * weightB);
			return Math.Min(blend / c, Math.Pow(blend / (c * k), 1.0 / 3.0));
		}

		public AxisAlignedBox3d Bounds()
		{
			var box = A.Bounds();
			box.Contain(B.Bounds());
            if (!ImplicitRFunctions.IsUnbounded(box))
                box.Expand(Math.Max(ExpandBounds * box.MaxDim, MaxBlendReach()));
			return box;
		}
	}








    /*
     *  Skeletal implicit ops
     */



    /// <summary>
    /// This class converts the interval [-falloff,falloff] to [0,1],
    /// Then applies Wyvill falloff function (1-t^2)^3.
    /// The result is a skeletal-primitive-like shape with 
    /// the distance=0 isocontour lying just before midway in
    /// the range (at the .ZeroIsocontour constant)
    /// </summary>
    public class DistanceFieldToSkeletalField : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d DistanceField;
        public double FalloffDistance;
        public const double ZeroIsocontour = 0.421875;

        public AxisAlignedBox3d Bounds()
        {
            AxisAlignedBox3d bounds = DistanceField.Bounds();
            bounds.Expand(FalloffDistance);
            return bounds;
        }

        public double Value(ref Vector3d pt)
        {
            double d = DistanceField.Value(ref pt);
            if (d > FalloffDistance)
                return 0;
            else if (d < -FalloffDistance)
                return 1.0;
            double a = (d + FalloffDistance) / (2 * FalloffDistance);
            double t = 1 - (a * a);
            return t * t * t;
        }
    }







    /// <summary>
    /// sum-blend
    /// </summary>
    public class SkeletalBlend3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public BoundedImplicitFunction3d B;

        public double Value(ref Vector3d pt)
        {
            return A.Value(ref pt) + B.Value(ref pt);
        }

        public AxisAlignedBox3d Bounds()
        {
            AxisAlignedBox3d box = A.Bounds();
            box.Contain(B.Bounds());
            box.Expand(0.25 * box.MaxDim);
            return box;
        }
    }



    /// <summary>
    /// Ricci blend
    /// </summary>
    public class SkeletalRicciBlend3d : BoundedImplicitFunction3d
    {
        public BoundedImplicitFunction3d A;
        public BoundedImplicitFunction3d B;
        public double BlendPower = 2.0;

        public double Value(ref Vector3d pt)
        {
            double a = A.Value(ref pt);
            double b = B.Value(ref pt);
            if ( BlendPower == 1.0 ) {
                return a + b;
            } else if (BlendPower == 2.0) {
                return Math.Sqrt(a*a + b*b);
            } else {
                return Math.Pow( Math.Pow(a,BlendPower) + Math.Pow(b,BlendPower), 1.0/BlendPower);
            }
        }

        public AxisAlignedBox3d Bounds()
        {
            AxisAlignedBox3d box = A.Bounds();
            box.Contain(B.Bounds());
            box.Expand(0.25 * box.MaxDim);
            return box;
        }
    }




    /// <summary>
    /// Boolean Union of N implicit functions, A OR B.
    /// Assumption is that both have surface at zero isocontour and 
    /// negative is inside.
    /// </summary>
    public class SkeletalRicciNaryBlend3d : BoundedImplicitFunction3d
    {
        public List<BoundedImplicitFunction3d> Children;
        public double BlendPower = 2.0;
        public double FieldShift = 0;

        public double Value(ref Vector3d pt)
        {
            int N = Children.Count;
            double f = 0;
            if (BlendPower == 1.0) {
                for (int k = 0; k < N; ++k)
                    f += Children[k].Value(ref pt);
            } else if (BlendPower == 2.0) {
                for (int k = 0; k < N; ++k) {
                    double v = Children[k].Value(ref pt);
                    f += v * v;
                }
                f = Math.Sqrt(f);
            } else {
                for (int k = 0; k < N; ++k) {
                    double v = Children[k].Value(ref pt);
                    f += Math.Pow(v, BlendPower);
                }
                f = Math.Pow(f, 1.0 / BlendPower);
            }
            return f + FieldShift;
        }

        public AxisAlignedBox3d Bounds()
        {
            var box = Children[0].Bounds();
            int N = Children.Count;
            for (int k = 1; k < N; ++k)
                box.Contain(Children[k].Bounds());
            box.Expand(0.25 * box.MaxDim);
            return box;
        }
    }





}
