using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3 {

	// [RMS] partial ellipse. 
	//   Note: Seems like there is something weird about start/end angles for elliptic arcs. 
	//   If I just evaluate the same way I would evaluate circular arc (eg lerp between angles),
	//   then the arc is too long (at least compared to how it "should" be in a .dxf file).
	//
	//   Currently the SampleT function corrects for this, based on formula from dxf.net.
	//   However possibly this is dxf-specific?
	//
	//   Possibly this is just inherent in the "angle" being used as parameter of the ellipse.
	//   Seems right at 0/90/180/270, but eg at t=45 degrees, the line to the point on the 
	//   ellipse will *not* be 45 deg from the x axis. So what do these angles mean, exactly??
	//
	// 	 This post http://adndevblog.typepad.com/autocad/2013/01/an-explanation-of-elliptical-arcs-dxf-group-code-41-for-lisp-and-ads-objectarx.html
	//   explains how to convert from a point on ellipse to "parametric angle", based
	//   on two concentric circles w/ radii of major/minor axes. Possibly that is what
	//   the formula in SampleT is doing?
	//
	public class EllipseArc2d : IParametricCurve2d
	{
		public Vector2d Center;
		public Vector2d Axis0, Axis1;
		public Vector2d Extent;
		public double AngleStartDeg;
		public double AngleEndDeg;
		public bool IsReversed;		// use cw orientation instead of ccw

		public EllipseArc2d(Vector2d center, double rotationAngleDeg, double extent0, double extent1,
		                 double startDeg, double endDeg) {
			Center = center;
			Matrix2d m = new Matrix2d(rotationAngleDeg * MathUtil.Deg2Rad);
			Axis0 = m * Vector2d.AxisX;
			Axis1 = m * Vector2d.AxisY;
			Extent = new Vector2d(extent0, extent1);
			IsReversed = false;
			AngleStartDeg = startDeg;
			AngleEndDeg = endDeg;
			if ( AngleEndDeg < AngleStartDeg )		// more than one turn below for eg (400, 10)
				AngleEndDeg += 360 * Math.Ceiling((AngleStartDeg - AngleEndDeg) / 360);
		}

		public EllipseArc2d(Vector2d center, Vector2d axis0, Vector2d axis1, Vector2d extent,
		                 double startDeg, double endDeg) {
			Center = center;
            Axis0 = axis0;
            Axis1 = axis1;
            Extent = extent;
			IsReversed = false;
			AngleStartDeg = startDeg;
			AngleEndDeg = endDeg;
			if ( AngleEndDeg < AngleStartDeg )		// more than one turn below for eg (400, 10)
				AngleEndDeg += 360 * Math.Ceiling((AngleStartDeg - AngleEndDeg) / 360);
		}


		public bool IsClosed {
			get { return false; }
		}


		public double ParamLength {
			get { return 1.0f; }
		}


		// t in range[0,1] spans arc
		public Vector2d SampleT(double t) {
			double theta = (IsReversed) ?
				(1-t)*AngleEndDeg + (t)*AngleStartDeg : 
				(1-t)*AngleStartDeg + (t)*AngleEndDeg;
			theta = theta * MathUtil.Deg2Rad;	
			double cost = Math.Cos(theta);
			double sint = Math.Sin(theta);

			// [RMS] adapted this formula from dxf.net. 
			double a = this.Extent.x, b = this.Extent.y;
			double a1 = a * sint;
			double b1 = b * cost;
			double radius = (a*b) / Math.Sqrt(b1*b1 + a1*a1);
			Vector2d v = new Vector2d(radius*cost, radius*sint);
			return Center + v.x*Axis0 + v.y*Axis1;

			// standard formula that produces incorrect ellipses (??)
			//double c = Math.Cos(theta), s = Math.Sin(theta);
			//return Center + (Extent.x * c * Axis0) + (Extent.y * s * Axis1);
		}


		// t in range[0,1] spans ellipse
		public Vector2d TangentT(double t) {
			double theta = (IsReversed) ?
				(1-t)*AngleEndDeg + (t)*AngleStartDeg : 
				(1-t)*AngleStartDeg + (t)*AngleEndDeg;
			theta = theta * MathUtil.Deg2Rad;	
			double cost = Math.Cos(theta);
			double sint = Math.Sin(theta);

			// [RMS] adapted this formula from dxf.net. 
			double a = this.Extent.x, b = this.Extent.y;
			double a1 = a * sint;
			double b1 = b * cost;

            double k = a1 * a1 + b1 * b1;
            double d = Math.Sqrt(k);
            //double k1 = (-a * b * sint) * d;
            double ddt = 0.5 * (1 / d) * ((2 * a * a * sint * cost) - (2 * b * b * cost * sint));
            //double k2 = ddt * (a * b * cost);

            double dx = ( (-a * b * sint) * d  -  ddt * (a * b * cost) ) / k;
            double dy = ( ( a * b * cost) * d  -  ddt * (a * b * sint) ) / k;

            Vector2d tangent = dx * Axis0 + dy * Axis1;
            if (IsReversed)
                tangent = -tangent;
            tangent.Normalize();
            return tangent;
		}



		// [TODO] could use RombergIntegral like BaseCurve2, but need
		// first-derivative function

		public bool HasArcLength { get {return false;} }

		public double ArcLength {
			get { throw new NotImplementedException("Ellipse2.ArcLength"); }
		}

		public Vector2d SampleArcLength(double a) {
			throw new NotImplementedException("Ellipse2.SampleArcLength");
		}


		public void Reverse() {
			IsReversed = ! IsReversed;
		}

        public IParametricCurve2d Clone() {
            return new EllipseArc2d(this.Center, this.Axis0, this.Axis1, this.Extent, this.AngleStartDeg, this.AngleEndDeg)
                { AngleEndDeg = this.AngleEndDeg, IsReversed = this.IsReversed };   // as set, the constructor would add turns to an end below the start
        }


        public bool IsTransformable { get { return true; } }
        public void Transform(ITransform2 xform)
        {
            var linear = new LinearTransform2(xform, Center, Math.Max(Math.Abs(Extent.x), Math.Abs(Extent.y)));
            if (linear.IsSimilarity) {
                Center = xform.TransformP(Center);
                Axis0 = xform.TransformN(Axis0);
                Axis1 = xform.TransformN(Axis1);
                Extent.x = linear.TransformLength(xform, Extent.x);
                Extent.y = linear.TransformLength(xform, Extent.y);
                return;
            }

            Vector2d axis0 = Axis0, axis1 = Axis1, extent = Extent;
            double shift = Ellipse2d.SetAxes(Extent.x * linear.Transform(Axis0), Extent.y * linear.Transform(Axis1), ref axis0, ref axis1, ref extent)
                * MathUtil.Rad2Deg;
            bool flat = Extent.x == 0 || Extent.y == 0;     // before
            if (!flat && (extent.x == 0 || extent.y == 0))
                throw new InvalidOperationException("EllipseArc2d.Transform: the transform flattens the arc to a line");

            // The angles are directions of points as seen from the center, not the parameter s of a*cos(s) + b*sin(s), in which the ellipse
            // is transformed: convert to s, turn, and convert back
            double sweep = AngleEndDeg - AngleStartDeg;
            double start = flat ? AngleStartDeg : scale_angle(scale_angle(AngleStartDeg, Extent.x, Extent.y) - shift, extent.y, extent.x);
            double end = flat ? AngleEndDeg : scale_angle(scale_angle(AngleEndDeg, Extent.x, Extent.y) - shift, extent.y, extent.x);
            if (sweep % 360 == 0)
                end = start + sweep;        // full turns stay exact

            Center = xform.TransformP(Center);
            Axis0 = axis0;
            Axis1 = axis1;
            Extent = extent;
            AngleStartDeg = start;
            AngleEndDeg = end;
        }

        // direction of the point (kx*cos(angle), ky*sin(angle)), with kx,ky > 0, in the same turn and quadrant as the angle
        static double scale_angle(double angleDeg, double ky, double kx)
        {
            double angle = angleDeg * MathUtil.Deg2Rad;
            double result = Math.Atan2(ky * Math.Sin(angle), kx * Math.Cos(angle)) * MathUtil.Rad2Deg;
            return result + 360 * Math.Round((angleDeg - result) / 360);
        }

    }
}
