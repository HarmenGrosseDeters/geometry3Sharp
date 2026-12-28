using System;

namespace g3
{
    // ported from WildMagic5 Ellipse2
    public class Ellipse2d : IParametricCurve2d
    {
        // An ellipse has center K, axis directions U[0] and U[1] (both
        // unit-length vectors), and extents e[0] and e[1] (both positive
        // numbers).  A point X = K+y[0]*U[0]+y[1]*U[1] is on the ellipse whenever
        // (y[0]/e[0])^2+(y[1]/e[1])^2 = 1.  The test for a point inside the
        // ellipse uses "<=" instead of "=" in the previous expression.  An
        // algebraic representation for the ellipse is
        //   1 = (X-K)^T * (U[0]*U[0]^T/e[0]^2 + U[1]*U[1]^T/e[1]^2) * (X-K)
        //     = (X-K)^T * M * (X-K)
        // where the superscript T denotes transpose.  Observe that U[i]*U[i]^T
        // is a matrix, not a scalar dot product.  The matrix M is symmetric.
        // The ellipse is also represented by a quadratic equation
        //   0 = a0 + a1*x[0] + a2*x[1] + a3*x[0]^2 + a4*x[0]*x[1] + a5*x[1]^2
        //     = a0 + [a1 a2]*X + X^T*[a3   a4/2]*X
        //                            [a4/2 a5  ]
        //     = C + B^T*X + X^T*A*X
        // where X = (x[0],x[1]).  This equation can be factored to the form
        // (X-K)^T*M*(X-K) = 1, where K = -A^{-1}*B/2, M = A/(B^T*A^{-1}*B/4-C).
        // To be an ellipse, M must have all positive eigenvalues.


        public Vector2d Center;
        public Vector2d Axis0, Axis1;
        public Vector2d Extent;
        public bool IsReversed;		// use cw orientation instead of ccw

		// Parameter angle of the point SampleT(0): 0 until a transform moves that point off Axis0 (as in Circle2d)
		internal double start_angle = 0;

        public Ellipse2d(Vector2d center, Vector2d axis0, Vector2d axis1, Vector2d extent) {
            Center = center;
            Axis0 = axis0;
            Axis1 = axis1;
            Extent.x = extent.x;
            Extent.y = extent.y;
            IsReversed = false;
        }

		public Ellipse2d(Vector2d center, Vector2d axis0, Vector2d axis1, double extent0, double extent1) {
            Center = center;
            Axis0 = axis0;
            Axis1 = axis1;
            Extent.x = extent0;
            Extent.y = extent1;
			IsReversed = false;
        }

		public Ellipse2d(Vector2d center, double rotationAngleDeg, double extent0, double extent1) {
			Center = center;
			Matrix2d m = new Matrix2d(rotationAngleDeg * MathUtil.Deg2Rad);
			Axis0 = m * Vector2d.AxisX;
			Axis1 = m * Vector2d.AxisY;
			Extent = new Vector2d(extent0, extent1);
			IsReversed = false;
		}

        // Compute M = sum_{i=0}^1 U[i]*U[i]^T/e[i]^2.
        public Matrix2d GetM() {
            Vector2d ratio0 = Axis0 / Extent[0];
            Vector2d ratio1 = Axis1 / Extent[1];
            return  new Matrix2d(ratio0, ratio0) + new Matrix2d(ratio1, ratio1);
        }

        // Compute M^{-1} = sum_{i=0}^1 U[i]*U[i]^T*e[i]^2.
        public Matrix2d GetMInverse()
        {
            Vector2d ratio0 = Axis0 * Extent[0];
            Vector2d ratio1 = Axis1 * Extent[1];
            return new Matrix2d(ratio0, ratio0) + new Matrix2d(ratio1, ratio1);
        }

        // construct the coefficients in the quadratic equation that represents
        // the ellipse.  'coeff' stores a0 through a5.  'A', 'B', and 'C' are as
        // described in the comments before the constructors.
        public double[] ToCoefficients()
        {
            Matrix2d A = Matrix2d.Zero;
            Vector2d B = Vector2d.Zero;
            double C = 0;
            ToCoefficients(ref A, ref B, ref C);
            double[] coeff = Convert(A, B, C);

            // Arrange for one of the x0^2 or x1^2 coefficients to be 1.
            double maxValue = Math.Abs(coeff[3]);
            int maxIndex = 3;
            double absValue = Math.Abs(coeff[5]);
            if (absValue > maxValue) {
                maxValue = absValue;
                maxIndex = 5;
            }

            double invMaxValue = ((double)1) / maxValue;
            for (int i = 0; i < 6; ++i) {
                if (i != maxIndex) {
                    coeff[i] *= invMaxValue;
                } else {
                    coeff[i] = (double)1;
                }
            }

            return coeff;
        }

        public void ToCoefficients(ref Matrix2d A, ref Vector2d B, ref double C)
        {
            Vector2d ratio0 = Axis0 / Extent[0];
            Vector2d ratio1 = Axis1 / Extent[1];
            A = new Matrix2d(ratio0, ratio0) + new Matrix2d(ratio1, ratio1);
            B = ((double)-2) * (A * Center);
            C = A.QForm(Center, Center) - (double)1;
        }

        /// <summary>
        /// Construct Center, Axis0/1 and Extent from the coefficients a0 through a5 of the quadratic equation (see the comments before the
        /// constructors). The equation can be multiplied with any number except 0. Extent.x is the longer half axis; a circle (up to
        /// rounding) gets Axis0 = (1,0). IsReversed is not changed. Returns false, and leaves the ellipse as it was, if the equation is not
        /// an ellipse: a hyperbola, a parabola, no points, or a single point, up to the rounding of the coefficients. An ellipse that is too small or too long to be told from these
        /// in the rounding of the coefficients is refused too: a radius below about 2e-8 times the distance of the center from the origin
        /// (0.12 at 5.7e6), or half axes in a ratio above about 5e7. Near these limits the result has few correct digits; take the
        /// coefficients relative to a point near the ellipse instead.
        /// </summary>
        public bool FromCoefficients(double[] coeff)
        {
            Matrix2d A = new Matrix2d(false);       // not the shared Matrix2d.Zero, Convert() writes into it
            Vector2d B = Vector2d.Zero;
            double C = 0;
            Convert(coeff, ref A, ref B, ref C);
            return FromCoefficients(A, B, C);
        }

        const double Rescale = 1.0 / InvRescale, InvRescale = 1.0 / (1L << 62) / (1L << 62);        // 2^124, 2^-124

        /// <summary> The same for the equation X^T*A*X + B^T*X + C = 0. Of A only the symmetric part counts. </summary>
        public bool FromCoefficients(Matrix2d A, Vector2d B, double C)
        {
            // Every multiple of the equation describes the same ellipse. Take the sign with positive eigenvalues, and a power of two (no
            // rounding) that keeps the products of two entries in the range of double.
            double scale = (A.m00 < 0) ? -1 : 1, largest = Math.Max(Math.Abs(A.m00), Math.Abs(A.m11));
            for (; largest > 1e120 && largest <= double.MaxValue; largest *= InvRescale)
                scale *= InvRescale;
            for (; largest < 1e-120 && largest > 0; largest *= Rescale)
                scale *= Rescale;
            double a00 = scale * A.m00, a11 = scale * A.m11, a01 = 0.5 * (scale * A.m01 + scale * A.m10);
            B = scale * B;
            C = scale * C;

            // Both eigenvalues are positive if and only if a00 and the determinant are. A determinant of the size of its rounding error is
            // that of a parabola as well as that of a very long ellipse. (The negated comparisons are also false for NaN.)
            double det = a00 * a11 - a01 * a01;
            if (!(det > MathUtil.Epsilon * (Math.Abs(a00 * a11) + a01 * a01)))
                return false;

            // Compute the center K = -A^{-1}*B/2.
            double invDet = 1.0 / det;
            Vector2d K = new Vector2d(
                -0.5 * invDet * (a11 * B.x - a01 * B.y),
                -0.5 * invDet * (a00 * B.y - a01 * B.x));

            // The equation is (X-K)^T*A*(X-K) = rightSide, with rightSide = -(K^T*A*K + B^T*K + C). Written as below it is stationary in K
            // (the last term is 0 for the exact K), so the rounding error of K does not reach it. If it is not above the rounding error of
            // the coefficients in the terms K^T*A*K, B^T*K/2 and C, the ellipse is empty or a point.
            double bx = 0.5 * B.x * K.x, by = 0.5 * B.y * K.y;
            double residual = K.x * (a00 * K.x + a01 * K.y + 0.5 * B.x) + K.y * (a01 * K.x + a11 * K.y + 0.5 * B.y);
            double rightSide = -(bx + by) - C - residual;
            double quadratic = Math.Abs(a00) * K.x * K.x + 2 * Math.Abs(a01 * K.x * K.y) + Math.Abs(a11) * K.y * K.y;
            if (!(rightSide > MathUtil.Epsilon * (Math.Max(Math.Abs(bx) + Math.Abs(by), quadratic) + Math.Abs(C))))
                return false;

            // Factor A into R*D*R^T (closed form for symmetric 2x2). The smaller eigenvalue comes from the determinant: mean - r loses its
            // digits for a long thin ellipse.
            double h = 0.5 * (a00 - a11);
            double r = Math.Sqrt(h * h + a01 * a01);
            double lambda1 = 0.5 * (a00 + a11) + r;
            double lambda0 = det / lambda1;                     // lambda0 <= lambda1, so Extent[0] >= Extent[1]

            // The eigenvector of lambda0 is perpendicular to both rows of A - lambda0*I. Take the longer candidate, (a01, lambda0-a00) or
            // (lambda0-a11, a01), and divide it by its larger entry: near a circle it is so short that Normalized gives (0,0).
            Vector2d u0 = Vector2d.AxisX;                       // circle: any axis works
            if (r > 4 * MathUtil.Epsilon * lambda1)
                u0 = (h >= 0) ? new Vector2d(a01 / (h + r), -1).Normalized : new Vector2d(-1, a01 / (r - h)).Normalized;

            Center = K;
            start_angle = 0;
            Axis0 = u0;
            Axis1 = new Vector2d(-u0.y, u0.x);
            Extent = new Vector2d(Math.Sqrt(rightSide) / Math.Sqrt(lambda0), Math.Sqrt(rightSide) / Math.Sqrt(lambda1));
            return true;
        }

        // Evaluate the quadratic function Q(X) = (X-K)^T * M * (X-K) - 1.
        public double Evaluate(Vector2d point)
        {
            Vector2d diff = point - Center;
            double ratio0 = Axis0.Dot(diff) / Extent[0];
            double ratio1 = Axis1.Dot(diff) / Extent[1];
            double value = ratio0 * ratio0 + ratio1 * ratio1 - (double)1;
            return value;
        }


        // Test whether the input point is inside or on the ellipse.  The point
        // is contained when Q(X) <= 0, where Q(X) is the function in the comment
        // before the function Evaluate().
        public bool Contains(Vector2d point)
        {
            return (Evaluate(point) <= (double)0);
        }


        static void Convert(double[] coeff, ref Matrix2d A, ref Vector2d B, ref double C)
        {
            C = coeff[0];
            B.x = coeff[1];
            B.y = coeff[2];
            A.m00 = coeff[3];
            A.m01 = ((double)0.5) * coeff[4];
            A.m10 = A.m01;
            A.m11 = coeff[5];
        }

        static double[] Convert(Matrix2d A, Vector2d B, double C)
        {
            double[] coeff = new double[6];
            coeff[0] = C;
            coeff[1] = B.x;
            coeff[2] = B.y;
            coeff[3] = A.m00;
            coeff[4] = 2.0 * A.m01;
            coeff[5] = A.m11;
            return coeff;
        }





		public bool IsClosed {
			get { return true; }
		}

		public void Reverse() {
			IsReversed = ! IsReversed;
		}

        public IParametricCurve2d Clone() {
            return new Ellipse2d(this.Center, this.Axis0, this.Axis1, this.Extent)
                { IsReversed = this.IsReversed, start_angle = this.start_angle };
        }


        public bool IsTransformable { get { return true; } }
        public void Transform(ITransform2 xform)
        {
            var linear = new LinearTransform2(xform);
            Center = xform.TransformP(Center);
            if (linear.IsSimilarity) {
                Axis0 = xform.TransformN(Axis0);
                Axis1 = xform.TransformN(Axis1);
                Extent.x = linear.TransformLength(xform, Extent.x);
                Extent.y = linear.TransformLength(xform, Extent.y);
            } else
                start_angle -= SetAxes(Extent.x * linear.Transform(Axis0), Extent.y * linear.Transform(Axis1), ref Axis0, ref Axis1, ref Extent);
        }

        /// <summary>
        /// Axes and extents of the ellipse a*cos(s) + b*sin(s), for any two vectors a and b: the image of an ellipse under a transform that
        /// stretches it is given by the images of its half axes, which are in general not perpendicular any more. Returns the angle f with
        /// a*cos(s) + b*sin(s) = extent.x*cos(s-f)*axis0 + extent.y*sin(s-f)*axis1; it is at most 45 degrees, so axis0 is the one near a.
        /// </summary>
        internal static double SetAxes(Vector2d a, Vector2d b, ref Vector2d axis0, ref Vector2d axis1, ref Vector2d extent)
        {
            // Without the size, so that the squares below stay in the range of double
            double size = Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y)));
            if (size == 0) {
                extent = Vector2d.Zero;     // all points in one: any axes
                return 0;
            }
            a /= size;
            b /= size;

            // The half axes are the longest and the shortest point: there the derivative of the squared length is 0
            double product = 2 * a.Dot(b), difference = (a.Length - b.Length) * (a.Length + b.Length);
            double f = 0.5 * (difference >= 0 ? Math.Atan2(product, difference) : Math.Atan2(-product, -difference));
            double c = Math.Cos(f), s = Math.Sin(f);
            Vector2d h0 = c * a + s * b, h1 = c * b - s * a;

            // The short one can have lost its digits: take it perpendicular to the long one, with the same area
            double area = a.x * b.y - a.y * b.x, long0 = h0.Length, long1 = h1.Length;
            if (long0 >= long1) {
                axis0 = h0 / long0;
                axis1 = (area < 0) ? new Vector2d(axis0.y, -axis0.x) : new Vector2d(-axis0.y, axis0.x);
                extent = size * new Vector2d(long0, Math.Abs(area) / long0);
            } else {
                axis1 = h1 / long1;
                axis0 = (area < 0) ? new Vector2d(-axis1.y, axis1.x) : new Vector2d(axis1.y, -axis1.x);
                extent = size * new Vector2d(Math.Abs(area) / long1, long1);
            }
            return f;
        }



        // angle in range [-2pi,2pi]
        public Vector2d SampleDeg(double degrees)
        {
            double theta = degrees * MathUtil.Deg2Rad;
            double c = Math.Cos(theta), s = Math.Sin(theta);
            return Center + (Extent.x * c * Axis0) + (Extent.y * s * Axis1);
        }

        // angle in range [-2pi,2pi]
        public Vector2d SampleRad(double radians)
        {
            double c = Math.Cos(radians), s = Math.Sin(radians);
            return Center + (Extent.x * c * Axis0) + (Extent.y * s * Axis1);
        }


		public double ParamLength {
			get { return 1.0f; }
		}

		// t in range[0,1] spans ellipse, from Axis0 (or where a transform moved that point)
		public Vector2d SampleT(double t) {
			double theta = start_angle + ((IsReversed) ? -t*MathUtil.TwoPI : t*MathUtil.TwoPI);
			double c = Math.Cos(theta), s = Math.Sin(theta);
            return Center + (Extent.x * c * Axis0) + (Extent.y * s * Axis1);
		}

		// t in range[0,1] spans ellipse
		public Vector2d TangentT(double t) {
			double theta = start_angle + ((IsReversed) ? -t*MathUtil.TwoPI : t*MathUtil.TwoPI);
			double c = Math.Cos(theta), s = Math.Sin(theta);
            Vector2d tangent = -Extent.x * s * Axis0 + Extent.y * c * Axis1;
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



        public double Area {
            get { return Math.PI * Extent.x * Extent.y; }
        }
		public double ApproxArcLen {
			get {
				// [RMS] from http://mathforum.org/dr.math/faq/formulas/faq.ellipse.html, 
				//   apparently due to Ramanujan
				double a = Math.Max(Extent.x, Extent.y);
				double b = Math.Min(Extent.x, Extent.y);
				double x = (a-b) / (a+b);
				double tx2 = 3*x*x;
				double denom = 10.0 + Math.Sqrt(4-tx2);
				return Math.PI * (a+b) * (1 + tx2 / denom );
			}
		}


    }
}
