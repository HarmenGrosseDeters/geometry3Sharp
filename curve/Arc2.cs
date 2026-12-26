using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Diagnostics;

namespace g3 {

	public class Arc2d : IParametricCurve2d
	{
		public Vector2d Center;
		public double Radius;
		public double AngleStartDeg;
		public double AngleEndDeg;
		public bool IsReversed;		// use cw orientation instead of ccw
		

		public Arc2d(Vector2d center, double radius, double startDeg, double endDeg)
		{
			IsReversed = false;
			Center = center;
			Radius = radius;
			AngleStartDeg = startDeg;
			AngleEndDeg = endDeg;
			if ( AngleEndDeg < AngleStartDeg )		// more than one turn below for eg (400, 10)
				AngleEndDeg += 360 * Math.Ceiling((AngleStartDeg - AngleEndDeg) / 360);

			// [TODO] handle full arcs, which should be circles?
		}


        /// <summary>
        /// Create Arc around center, **counter-clockwise** from start to end points.
        /// Points must both be the same distance from center (ie on circle)
        /// </summary>
        public Arc2d(Vector2d vCenter, Vector2d vStart, Vector2d vEnd)
        {
            IsReversed = false;
            SetFromCenterAndPoints(vCenter, vStart, vEnd);
        }


        /// <summary>
        /// Initialize Arc around center, **counter-clockwise** from start to end points.
        /// Points must both be the same distance from center (ie on circle)
        /// </summary>
        public void SetFromCenterAndPoints(Vector2d vCenter, Vector2d vStart, Vector2d vEnd)
        {
            Vector2d ds = vStart - vCenter;
            Vector2d de = vEnd - vCenter;
            Debug.Assert(Math.Abs(ds.LengthSquared - de.LengthSquared) < MathUtil.ZeroTolerancef);
            AngleStartDeg = Math.Atan2(ds.y, ds.x) * MathUtil.Rad2Deg;
            AngleEndDeg = Math.Atan2(de.y, de.x) * MathUtil.Rad2Deg;
            if (AngleEndDeg < AngleStartDeg)
                AngleEndDeg += 360;
            Center = vCenter;
            Radius = ds.Length;
        }



		public Vector2d P0 {
			get { return SampleT(0.0); }
		}
		public Vector2d P1 {
			get { return SampleT(1.0); }
		}

        public double Curvature
        {
            get { return 1.0 / Radius; }
        }
        public double SignedCurvature
        {
            get { return (IsReversed) ? (-1.0 / Radius) : (1.0 / Radius); }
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
			double c = Math.Cos(theta), s = Math.Sin(theta);
			return new Vector2d(Center.x + Radius*c, Center.y + Radius*s);
		}


        public Vector2d TangentT(double t)
        {
			double theta = (IsReversed) ?
				(1-t)*AngleEndDeg + (t)*AngleStartDeg : 
				(1-t)*AngleStartDeg + (t)*AngleEndDeg;
			theta = theta * MathUtil.Deg2Rad;
            Vector2d tangent = new Vector2d(-Math.Sin(theta), Math.Cos(theta));
            if (IsReversed)
                tangent = -tangent;
            tangent.Normalize();
            return tangent;
        }


		public bool HasArcLength { get {return true;} }

		public double ArcLength {
			get {
				return (AngleEndDeg-AngleStartDeg) * MathUtil.Deg2Rad * Radius;
			}
		}

		public Vector2d SampleArcLength(double a) {
            if ( ! (ArcLength > 0))
                return (a < 0.5) ? SampleT(0) : SampleT(1);
			double t = a / ArcLength;
			double theta = (IsReversed) ?
				(1-t)*AngleEndDeg + (t)*AngleStartDeg : 
				(1-t)*AngleStartDeg + (t)*AngleEndDeg;
			theta = theta * MathUtil.Deg2Rad;
			double c = Math.Cos(theta), s = Math.Sin(theta);
			return new Vector2d(Center.x + Radius*c, Center.y + Radius*s);
		}

		public void Reverse() {
			IsReversed = ! IsReversed;
		}

        public IParametricCurve2d Clone() {
            return new Arc2d(this.Center, this.Radius, this.AngleStartDeg, this.AngleEndDeg) 
                { AngleEndDeg = this.AngleEndDeg, IsReversed = this.IsReversed };   // as set, the constructor would add turns to an end below the start
        }


        /// <summary> The same curve as an arc of an ellipse, which can take every transform that does not flatten it to a line. </summary>
        public EllipseArc2d ToEllipseArc()
        {
            return new EllipseArc2d(Center, Vector2d.AxisX, Vector2d.AxisY, new Vector2d(Radius, Radius), AngleStartDeg, AngleEndDeg)
                { AngleEndDeg = this.AngleEndDeg, IsReversed = this.IsReversed };   // as set, as in Clone()
        }

        /// <summary> False if the transform turns the curve into an ellipse. (A point stays a point.) </summary>
        internal bool CanTransform(ITransform2 xform)
        {
            return Radius == 0 || new LinearTransform2(xform).IsSimilarity;
        }

        public bool IsTransformable { get { return true; } }

        /// <summary>
        /// Throws InvalidOperationException, and changes nothing, if the transform turns the arc into an arc of an ellipse (a scale that
        /// differs in x and y). For such transforms use ToEllipseArc(), or CurveUtils2.TransformCurve(). (Both
        /// throw too if the transform flattens the arc to a line.)
        /// </summary>
        public void Transform(ITransform2 xform)
        {
            if (CanTransform(xform) == false)
                throw new InvalidOperationException("Arc2d.Transform: the transform turns the arc into an arc of an ellipse, use ToEllipseArc() or CurveUtils2.TransformCurve()");

            Vector2d vCenter = xform.TransformP(Center);
            Vector2d vStart = xform.TransformP((IsReversed) ? P1 : P0);
            Vector2d vEnd = xform.TransformP((IsReversed) ? P0 : P1);
            double sweep = AngleEndDeg - AngleStartDeg;

            // a mirroring transform turns the counter-clockwise arc into a clockwise one: the arc now runs
            // counter-clockwise from vEnd to vStart, and IsReversed flips so that P0 still maps to P0
            Vector2d ax = xform.TransformP(Center + Vector2d.AxisX) - vCenter;
            Vector2d ay = xform.TransformP(Center + Vector2d.AxisY) - vCenter;
            if (ax.Perp.Dot(ay) > 0) {      // Perp = (y,-x), so this is -det
                SetFromCenterAndPoints(vCenter, vEnd, vStart);
                IsReversed = !IsReversed;
            } else {
                SetFromCenterAndPoints(vCenter, vStart, vEnd);
            }

            // the points give the sweep only up to full turns: an arc of 360 degrees has the same points as one of 0
            double turns = Math.Round((sweep - (AngleEndDeg - AngleStartDeg)) / 360);
            if (turns != 0)
                AngleEndDeg += 360 * turns;
            if (sweep >= 0 && AngleEndDeg < AngleStartDeg)     // rounding
                AngleEndDeg = AngleStartDeg;
        }



        public AxisAlignedBox2d Bounds {
            get {
                // extrema of arc are P0, P1, and any axis-crossings that lie in arc span.
                // We can compute bounds of axis-crossings in normalized space and then scale/translate.
                int k = MathUtil.ToIntSaturating(AngleStartDeg / 90.0);
                if (k * 90 < AngleStartDeg) 
                    k++;
                int stop_k = MathUtil.ToIntSaturating(AngleEndDeg / 90);       
                if (stop_k * 90 > AngleEndDeg)
                    stop_k--;
                // [TODO] we should only ever need to check at most 4 here, right? then we have gone a circle...
                AxisAlignedBox2d bounds = AxisAlignedBox2d.Empty;
                while (k <= stop_k) {
                    int i = ((k++ % 4) + 4) % 4;       // k is negative for negative angles
                    bounds.Contain(bounds_dirs[i]);
                }
                bounds.Scale(Radius); bounds.Translate(Center);
                bounds.Contain(P0); bounds.Contain(P1);
                return bounds;
            }
        }
        private static readonly Vector2d[] bounds_dirs = new Vector2d[4] {
            Vector2d.AxisX, Vector2d.AxisY, -Vector2d.AxisX, -Vector2d.AxisY };




        public double Distance(Vector2d point)
        {
            Vector2d PmC = point - Center;
            double lengthPmC = PmC.Length;
            if (lengthPmC > MathUtil.Epsilon) {
                Vector2d dv = PmC / lengthPmC;
				double theta = Math.Atan2(dv.y, dv.x) * MathUtil.Rad2Deg;
				if ( ! (theta >= AngleStartDeg && theta <= AngleEndDeg) ) {
					double ctheta = MathUtil.ClampAngleDeg(theta, AngleStartDeg, AngleEndDeg);
                    double radians = ctheta * MathUtil.Deg2Rad;
					double c = Math.Cos(radians), s = Math.Sin(radians);
                    Vector2d pos = new Vector2d(Center.x + Radius * c, Center.y + Radius * s);
					return pos.Distance(point);
                } else {
					return Math.Abs(lengthPmC - Radius);
                }
            } else {
                return Radius;
            }
        }


        public Vector2d NearestPoint(Vector2d point)
        {
            Vector2d PmC = point - Center;
            double lengthPmC = PmC.Length;
            if (lengthPmC > MathUtil.Epsilon) {
                Vector2d dv = PmC / lengthPmC;
                double theta = Math.Atan2(dv.y, dv.x);
                theta *= MathUtil.Rad2Deg;
                theta = MathUtil.ClampAngleDeg(theta, AngleStartDeg, AngleEndDeg);
                theta = MathUtil.Deg2Rad * theta;
                double c = Math.Cos(theta), s = Math.Sin(theta);
                return new Vector2d(Center.x + Radius * c, Center.y + Radius * s);
            } else 
                return SampleT(0.5);        // all points equidistant
        }


	}
}
