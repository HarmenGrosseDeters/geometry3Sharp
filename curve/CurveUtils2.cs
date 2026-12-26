using System;
using System.Collections.Generic;

namespace g3 
{
	public static class CurveUtils2 
	{


        public static IParametricCurve2d Convert(Polygon2d poly)
        {
            ParametricCurveSequence2 seq = new ParametricCurveSequence2();
            int N = poly.VertexCount;
            for (int i = 0; i < N; ++i)
                seq.Append(new Segment2d(poly[i], poly[(i + 1)%N]));
            seq.IsClosed = true;
            return seq;
        }


		// 2D curve utils?
		public static double SampledDistance(IParametricCurve2d c, Vector2d point, int N = 100)
		{
			double tMax = c.ParamLength;
			double min_dist = double.MaxValue;
			for ( int i = 0; i <= N; ++i ) {
				double fT = (double)i / (double)N;
				fT *= tMax;
				Vector2d p = c.SampleT(fT);
				double d = p.DistanceSquared(point);
				if ( d < min_dist )
					min_dist = d;
			}
			return Math.Sqrt(min_dist);
		}


        /// <summary>
        /// Transform the curve and return it. If the transform turns a Circle2d or Arc2d into an ellipse (a scale that differs in x and y), the
        /// result is a new Ellipse2d or EllipseArc2d with the same start and direction, and c stays as it is; every other curve is changed
        /// in place. Throws if an arc is flattened to a line.
        /// </summary>
        public static IParametricCurve2d TransformCurve(IParametricCurve2d c, ITransform2 xform)
        {
            if (c is Circle2d circle && circle.CanTransform(xform) == false)
                c = circle.ToEllipse();
            else if (c is Arc2d arc && arc.CanTransform(xform) == false)
                c = arc.ToEllipseArc();
            c.Transform(xform);
            return c;
        }


        /// <summary>
        /// if the children of C are a tree, iterate through all the leaves
        /// </summary>
        public static IEnumerable<IParametricCurve2d> LeafCurvesIteration(IParametricCurve2d c)
        {
            if (c is IMultiCurve2d) {
                var multiC = c as IMultiCurve2d;
                foreach ( IParametricCurve2d c2 in multiC.Curves ) {
                    foreach (var c3 in LeafCurvesIteration(c2))
                        yield return c3;
                }
            } else
                yield return c;
        }


        public static List<IParametricCurve2d> Flatten(List<IParametricCurve2d> curves)
        {
            List<IParametricCurve2d> l = new List<IParametricCurve2d>();
            foreach ( IParametricCurve2d sourceC in curves) {
                foreach (var c in LeafCurvesIteration(sourceC))
                    l.Add(c);
            }
            return l;
        }
        public static List<IParametricCurve2d> Flatten(IParametricCurve2d curve) {
            return new List<IParametricCurve2d>(LeafCurvesIteration(curve));
        }


        // returns largest scalar coordinate value, useful for converting to integer coords
        public static Vector2d GetMaxOriginDistances(IEnumerable<Vector2d> vertices)
		{
			Vector2d max = Vector2d.Zero;
			foreach (Vector2d v in vertices) {
				double x = Math.Abs(v.x);
				if (x > max.x) max.x = x;
				double y = Math.Abs(v.y);
				if (y > max.y) max.y = y;
			}
			return max;
		}


		public static int FindNearestVertex(Vector2d pt, IEnumerable<Vector2d> vertices) {
			int i = 0;
			int iNearest = -1;
			double nearestSqr = double.MaxValue;
			foreach ( Vector2d v in vertices ) {
				double d = v.DistanceSquared(pt);
				if ( d < nearestSqr ) {
					nearestSqr = d;
					iNearest = i;
				}
				i++;
			}
			return iNearest;
		}


        public static Vector2d CentroidVtx(IEnumerable<Vector2d> vertices)
        {
            Vector2d c = Vector2d.Zero;
            int count = 0;
            foreach (Vector2d v in vertices) {
                c += v;
                count++;
            }
            if (count > 1)
                c /= (double)count;
            return c;
        }




        public static void LaplacianSmooth(IList<Vector2d> vertices, double alpha, int iterations, bool is_loop, bool in_place = false)
        {
            int N = vertices.Count;
            if (N == 0)
                return;
            Vector2d[] temp = null;
            if (in_place == false)
                temp = new Vector2d[N];
            IList<Vector2d> set = (in_place) ? vertices : temp;

            double beta = 1.0 - alpha;
            for (int ii = 0; ii < iterations; ++ii) {
                if (is_loop) {
                    for (int i = 0; i < N; ++i) {
                        Vector2d c = (vertices[(i + N - 1) % N] + vertices[(i + 1) % N]) * 0.5;
                        set[i] = beta * vertices[i] + alpha * c;
                    }
                } else {
                    set[0] = vertices[0]; set[N - 1] = vertices[N - 1];
                    for (int i = 1; i < N-1; ++i) {
                        Vector2d c = (vertices[i-1] + vertices[i+1]) * 0.5;
                        set[i] = beta * vertices[i] + alpha * c;
                    }
                }

                if (in_place == false) {
                    for (int i = 0; i < N; ++i)
                        vertices[i] = set[i];
                }
            }
        }





        /// <summary>
        /// Constrained laplacian smoothing of input polygon, alpha X iterations.
        /// vertices are only allowed to move at most max_dist from constraint
        /// if bAllowShrink == false, vertices are kept outside input polygon
        /// if bAllowGrow == false, vertices are kept inside input polygon
        /// (a vertex is not moved in an iteration if the middle of its neighbours or its new position is on the wrong side;
        /// a new position on an edge, within rounding, is on neither side)
        /// 
        /// max_dist is measured from vertex[i] to original_vertex[i], unless
        /// you set bPerVertexDistances = false, then distance to original polygon
        /// is used (which is much more expensive)
        /// 
        /// [TODO] this is pretty hacky...could be better in lots of ways...
        /// 
        /// </summary>
        public static void LaplacianSmoothConstrained(Polygon2d poly, double alpha, int iterations, 
            double max_dist, bool bAllowShrink, bool bAllowGrow, bool bPerVertexDistances = true)
        {
            Polygon2d origPoly = new Polygon2d(poly);

            int N = poly.VertexCount;
            Vector2d[] newV = new Vector2d[poly.VertexCount];

            double max_dist_sqr = max_dist * max_dist;

            // a point this close to an edge is on it, up to rounding
            AxisAlignedBox2d bounds = origPoly.GetBounds();
            double on_edge = 8 * MathUtil.Epsilon * Math.Max(Math.Max(-bounds.Min.x, bounds.Max.x), Math.Max(-bounds.Min.y, bounds.Max.y));

            double beta = 1.0 - alpha;
            for (int ii = 0; ii < iterations; ++ii) {
                for (int i = 0; i < N; ++i ) {
                    Vector2d curpos = poly[i];
                    Vector2d smoothpos = (poly[(i + N - 1) % N] + poly[(i + 1) % N]) * 0.5;

                    bool is_constrained = (bAllowShrink == false || bAllowGrow == false);
                    if (is_constrained && is_allowed(origPoly, smoothpos, bAllowShrink, bAllowGrow) == false) {
                        newV[i] = curpos;
                        continue;
                    }

                    Vector2d newpos = beta * curpos + alpha * smoothpos;
                    // (halve the step until it is within max_dist; when the halving stalls, one ulp from curpos,
                    // where (newpos + curpos) * 0.5 rounds back to newpos, keep curpos)
                    if (bPerVertexDistances) {
                        while (origPoly[i].DistanceSquared(newpos) > max_dist_sqr) {
                            if (halve_step(ref newpos, curpos) == false)
                                break;
                        }
                    } else {
                        while ( origPoly.DistanceSquared(newpos) > max_dist_sqr ) {
                            if (halve_step(ref newpos, curpos) == false)
                                break;
                        }
                    }

                    // the way to smoothpos can cross the polygon, so the end of the step can be on the other side
                    // (a step along an edge ends on it, and only rounding says on which side)
                    if (is_constrained && is_allowed(origPoly, newpos, bAllowShrink, bAllowGrow) == false
                         && origPoly.DistanceSquared(newpos) > on_edge * on_edge)
                        newpos = curpos;
                    newV[i] = newpos;
                }

                for (int i = 0; i < N; ++i)
                    poly[i] = newV[i];
            }
        }




        static bool is_allowed(Polygon2d origPoly, Vector2d pos, bool bAllowShrink, bool bAllowGrow)
        {
            return origPoly.Contains(pos) ? bAllowShrink : bAllowGrow;
        }


        // one step of the halving in LaplacianSmoothConstrained. Each coordinate either moves strictly closer to curpos or
        // stays; once no coordinate moves (the halving stalls), newpos is set to curpos and the result is false: the loop
        // ends there
        static bool halve_step(ref Vector2d newpos, Vector2d curpos)
        {
            Vector2d next = (newpos + curpos) * 0.5;
            if (next == newpos) {
                newpos = curpos;
                return false;
            }
            newpos = next;
            return true;
        }


        public static void LaplacianSmoothConstrained(GeneralPolygon2d solid, double alpha, int iterations, double max_dist, bool bAllowShrink, bool bAllowGrow)
        {
            LaplacianSmoothConstrained(solid.Outer, alpha, iterations, max_dist, bAllowShrink, bAllowGrow);
            foreach (Polygon2d hole in solid.Holes) {
                CurveUtils2.LaplacianSmoothConstrained(hole, alpha, iterations, max_dist, bAllowShrink, bAllowGrow);
            }
        }



		/// <summary>
		/// return list of objects for which keepF(obj) returns true
		/// </summary>
		public static List<T> Filter<T>(List<T> objects, Func<T, bool> keepF)
		{
			List<T> result = new List<T>(objects.Count);
			foreach (var obj in objects) {
				if (keepF(obj))
					result.Add(obj);
			}
			return result;
		}


		/// <summary>
		/// Split the input list into two new lists, based on predicate (set1 == true)
		/// </summary>
		public static void Split<T>(List<T> objects, out List<T> set1, out List<T> set2, Func<T, bool> splitF)
		{
			set1 = new List<T>();
			set2 = new List<T>();
			foreach (var obj in objects) {
				if (splitF(obj))
					set1.Add(obj);
				else
					set2.Add(obj);
			}
		}



        public static Polygon2d SplitToTargetLength(Polygon2d poly, double length)
        {
            Polygon2d result = new Polygon2d();
            if (poly.VertexCount == 0)
                return result;
            result.AppendVertex(poly[0]);
            for (int j = 0; j < poly.VertexCount; ++j) {
                int next = (j + 1) % poly.VertexCount;
                double len = poly[j].Distance(poly[next]);
                if (len < length) {
                    if (j < poly.VertexCount - 1)       // the closing edge ends at vertex 0, already added
                        result.AppendVertex(poly[next]);
                    continue;
                }

                // (a length of +0 would ask for int.MaxValue points on this edge; the input is not changed. -0 gave int.MinValue
                // steps, no split, and still does)
                if (length == 0 && 1.0 / length > 0 && len > 0)
                    throw new ArgumentException("CurveUtils2.SplitToTargetLength: length must not be 0", nameof(length));
                int steps = MathUtil.ToIntSaturating(Math.Ceiling(len / length));
                for (int k = 1; k < steps; ++k) {
                    double t = (double)(k) / (double)steps;
                    Vector2d v = (1.0 - t) * poly[j] + (t) * poly[next];
                    result.AppendVertex(v);
                }

                if (j < poly.VertexCount - 1) {
                    Util.gDevAssert(poly[j].Distance(result.Vertices[result.VertexCount - 1]) > 0.0001);
                    result.AppendVertex(poly[next]);
                }
            }

            return result;
        }




        /// <summary>
        /// Remove polygons and polygon-holes smaller than minArea, and holes without area
        /// </summary>
        public static List<GeneralPolygon2d> FilterDegenerate(List<GeneralPolygon2d> polygons, double minArea)
        {
            List<GeneralPolygon2d> result = new List<GeneralPolygon2d>(polygons.Count);
            List<Polygon2d> filteredHoles = new List<Polygon2d>();
            foreach (var poly in polygons) {
                if (poly.Outer.Area < minArea)
                    continue;
                if (poly.Holes.Count == 0) {
                    result.Add(poly);
                    continue;
                }
                filteredHoles.Clear();
                for ( int i = 0; i < poly.Holes.Count; ++i ) {
                    Polygon2d hole = poly.Holes[i];
                    double area = hole.Area;
                    if (area > minArea || (area == minArea && area > 0))
                        filteredHoles.Add(hole);
                }
                if ( filteredHoles.Count != poly.Holes.Count ) {
                    poly.ClearHoles();
                    foreach (var h in filteredHoles)
                        poly.AddHole(h, false, false);
                }
                result.Add(poly);
            }
            return result;
        }



    }
}
