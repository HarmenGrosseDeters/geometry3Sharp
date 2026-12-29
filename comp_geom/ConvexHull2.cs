using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;

namespace g3
{
    // Port of Wm5ConvexHull2 from WildMagic5 library by David Eberly / geometrictools.com

    // The input to the constructor is the array of vertices whose convex hull
    // is required.  If you want ConvexHull2 to delete the vertices during
    // destruction, set bOwner to 'true'.  Otherwise, you own the vertices and
    // must delete them yourself.
    //
    // You have a choice of two modes: QT_DOUBLE decides the side of a point exactly (ExactPredicates); QT_INT64 scales the
    // points to [0,2^{20}]^2, which gives up a lot of precision and is not faster. These two are the only supported modes. The modes of the original (QT_INTEGER, scaling to
    // [0,2^{24}]^2; QT_RATIONAL, exact arithmetic; QT_FILTERED) were never ported: the constructor throws a
    // NotImplementedException for them.


    /// <summary>
    /// Construct convex hull of a set of 2D points. Supported query types: QT_DOUBLE (exact side tests) and QT_INT64
    /// (points scaled to a 2^20 grid); QT_INTEGER, QT_RATIONAL and QT_FILTERED throw NotImplementedException.
    /// 
    /// HullIndices provides ordered indices of vertices of input points that form hull.
    /// With QT_DOUBLE the ring is counterclockwise and has every corner of the hull. It can also have input points that lie on a hull edge
    /// between two corners (common for points on a grid or on lines). Where only corners are wanted, remove each point with
    /// ExactPredicates.Orient2d(previous, point, next) == 0.
    /// </summary>
    public class ConvexHull2
    {
        //QueryNumberType mQueryType = QueryNumberType.QT_DOUBLE;
        IList<Vector2d> mVertices;
        int mNumVertices;

        int mDimension;
        int mNumSimplices;

        double mEpsilon;

        Vector2d[] mSVertices;
        int[] mIndices;

        Query2 mQuery;
        Vector2d mLineOrigin;
        Vector2d mLineDirection;


        /*
         * Outputs
         */

        public int Dimension {
            get { return mDimension; }
        }

        /// <summary>
        /// Number of convex polygon edges
        /// </summary>
        public int NumSimplices {
            get { return mNumSimplices; }
        }


        /// <summary>
        ///   array of indices into V that represent the convex polygon edges (NumSimplices total elements)
        /// The i-th edge has vertices
        ///   vertex[0] = V[I[i]]
        ///   vertex[1] = V[I[(i+1) % SQ]]
        /// </summary>
        public int[] HullIndices {
            get { return mIndices; }
        }


        /// <summary>
        /// Compute convex hull of input points. 
        /// epsilon is only used for check if points lie on a line (1d hull), not for rest of compute.
        /// Throws ArgumentException if a point has a NaN or infinite coordinate (the hull is undefined, and the
        /// predicates would fail with an ArithmeticException deep inside).
        /// </summary>
        public ConvexHull2(IList<Vector2d> vertices, double epsilon, QueryNumberType queryType)
        {
            for (int i = 0; i < vertices.Count; ++i)
                if (vertices[i].IsFinite == false)
                    throw new ArgumentException("ConvexHull2: vertex " + i + " is not finite");
            //mQueryType = queryType;
            mVertices = vertices;
            mNumVertices = vertices.Count;
            mDimension = 0;
            mNumSimplices = 0;
            mIndices = null;
            mSVertices = null;

            mEpsilon = epsilon;

            mQuery = null;

            mLineOrigin = Vector2d.Zero;
            mLineDirection = Vector2d.Zero;

            // The dimension and the queries are computed on a copy of the points scaled by an exact power of two so that the
            // extent is in [1, 2): Vector2d.GetInformation normalizes a direction with the absolute MathUtil.Epsilon, which
            // made a set with an extent of about 2^-52 and below one-dimensional (or gave a wrong ring), whatever epsilon.
            // The scaling is exact, so ordinary extents give the same results bit for bit. The test for a single point
            // (extent below epsilon, an absolute length) is made here on the original extent. The hull indices and the hull
            // polygon refer to the original points.
            IList<Vector2d> work = vertices;
            if (mNumVertices > 0 && epsilon < 1) {
                int k;
                double extent = Extent(vertices, out k);
                if (extent < epsilon) {
                    mDimension = 0;
                    return;
                }
                if (k != 0) {
                    var scaled = new Vector2d[mNumVertices];
                    for (int i = 0; i < mNumVertices; ++i)
                        scaled[i] = new Vector2d(ExactPoint3.ScaleB(vertices[i].x, -k), ExactPoint3.ScaleB(vertices[i].y, -k));
                    work = scaled;
                }
            }

            Vector2d.Information info;
            Vector2d.GetInformation(work, mEpsilon, out info);
            if (info.mDimension == 0) {
                mDimension = 0;
                mIndices = null;
                return;
            }

            if (info.mDimension == 1) {
                // The set is (nearly) collinear.  The caller is responsible for
                // creating a ConvexHull1 object.
                mDimension = 1;
                mLineOrigin = mVertices[info.mExtreme[0]];      // (info.mOrigin is that point of the scaled copy)
                mLineDirection = info.mDirection0;
                return;
            }

            int i0 = info.mExtreme[0];
            int i1 = info.mExtreme[1];
            int i2 = info.mExtreme[2];

            // QT_DOUBLE decides the sides exactly, on the points as given (up to the power of two): a determinant of the
            // coordinates in the unit square, rounded twice, contradicted itself on collinear and repeated points, and the
            // ring then repeated vertices and left points outside.
            int orientation = 0;
            if (queryType == QueryNumberType.QT_DOUBLE) {
                orientation = ExactPredicates.Orient2d(work[i0], work[i1], work[i2]);
                // the third extreme point is chosen by a rounded distance: it can be on the line while another point is not
                for (int i = 0; orientation == 0 && i < mNumVertices; ++i) {
                    orientation = ExactPredicates.Orient2d(work[i0], work[i1], work[i]);
                    if (orientation != 0)
                        i2 = i;
                }
                if (orientation == 0) {
                    // every point is exactly on the line of the first two
                    mDimension = 1;
                    mLineOrigin = mVertices[i0];
                    mLineDirection = info.mDirection0;
                    return;
                }
            }

            mDimension = 2;

            mSVertices = new Vector2d[mNumVertices];

            if (queryType != QueryNumberType.QT_RATIONAL && queryType != QueryNumberType.QT_FILTERED) {

                // Transform the vertices to the square [0,1]^2.
                Vector2d minValue = new Vector2d(info.mMin[0], info.mMin[1]);
                double scale = ((double)1) / info.mMaxRange;
                for (int i = 0; i < mNumVertices; ++i) {
                    mSVertices[i] = (work[i] - minValue) * scale;
                }

                double expand;
                if (queryType == QueryNumberType.QT_INT64) {
                    // Scale the vertices to the square [0,2^{20}]^2 to allow use of
                    // 64-bit integers.
                    expand = (double)(1 << 20);
                    mQuery = new Query2Int64(mSVertices);

                } else if (queryType == QueryNumberType.QT_INTEGER) {
                    throw new NotImplementedException("ConvexHull2: Query type QT_INTEGER is not implemented; the supported query types are QT_DOUBLE and QT_INT64");
                    // Scale the vertices to the square [0,2^{24}]^2 to allow use of
                    // Integer.
                    //expand = (double)(1 << 24);
                    //mQuery = new Query2Integer(mNumVertices, mSVertices);
                } else {  // queryType == Query::QT_double
                    // No scaling for floating point.
                    expand = (double)1;
                    mQuery = new Query2Exact(work);
                }

                for (int i = 0; i < mNumVertices; ++i) 
                    mSVertices[i] *= expand;

            } else {
                throw new NotImplementedException("ConvexHull2: Query type " + queryType + " is not implemented; the supported query types are QT_DOUBLE and QT_INT64");

                // No transformation needed for exact rational arithmetic or filtered
                // predicates.
                //for (int i = 0; i < mSVertices.Length; ++i)
                //    mSVertices[i] = mVertices[i];

                //if (queryType == Query::QT_RATIONAL) {
                //    mQuery = new Query2Rational(mNumVertices, mSVertices);
                //} else { // queryType == Query::QT_FILTERED
                //    mQuery = new Query2Filtered(mNumVertices, mSVertices,
                //        mEpsilon);
                //}
            }


            Edge edge0 = null;
            Edge edge1 = null;
            Edge edge2 = null;

            bool ccw = (orientation == 0) ? info.mExtremeCCW : orientation > 0;
            if (ccw) {
                edge0 = new Edge(i0, i1);
                edge1 = new Edge(i1, i2);
                edge2 = new Edge(i2, i0);
            } else {
                edge0 = new Edge(i0, i2);
                edge1 = new Edge(i2, i1);
                edge2 = new Edge(i1, i0);
            }

            edge0.Insert(edge2, edge1);
            edge1.Insert(edge0, edge2);
            edge2.Insert(edge1, edge0);

            Edge hull = edge0;

            // ideally we insert points in random order. but instead of
            // generating a permutation, just insert them using modulo-indexing, 
            // which is in the ballpark...
            int ii = 0;
            do {
                if (!Update(ref hull, ii))
                    return;
                ii = (ii + MathUtil.ModuloIterationStep(mNumVertices)) % mNumVertices;
            } while (ii != 0);

            // original code, vastly slower in pathological cases
            //for (int i = 0; i < mNumVertices; ++i) {
            //    if ( ! Update(ref hull, i) )
            //        return;
            //}

            hull.GetIndices(ref mNumSimplices, ref mIndices);
        }



        // the larger side of the bounding box of the points, and its exponent k with extent in [2^k, 2^(k+1)): for a difference
        // that overflows (coordinates of both signs near the double range) the extent is infinite and k is taken from half of it
        static double Extent(IList<Vector2d> v, out int k)
        {
            double minx = v[0].x, maxx = minx, miny = v[0].y, maxy = miny;
            for (int i = 1; i < v.Count; ++i) {
                minx = Math.Min(minx, v[i].x); maxx = Math.Max(maxx, v[i].x);
                miny = Math.Min(miny, v[i].y); maxy = Math.Max(maxy, v[i].y);
            }
            double range = Math.Max(maxx - minx, maxy - miny);
            k = double.IsInfinity(range) ? ExtentExponent(Math.Max(0.5 * maxx - 0.5 * minx, 0.5 * maxy - 0.5 * miny)) + 1 : ExtentExponent(range);
            return range;
        }

        // k with extent in [2^k, 2^(k+1)); 0 for an extent that is zero, or not finite
        internal static int ExtentExponent(double extent)
        {
            if (!(extent > 0) || double.IsInfinity(extent))
                return 0;
            int shift = 0;
            if (extent < 2.2250738585072014e-308) {         // subnormal: scale up (exact) to read the exponent
                extent *= 18446744073709551616.0;           // 2^64
                shift = 64;
            }
            return (int)((BitConverter.DoubleToInt64Bits(extent) >> 52) & 0x7FF) - 1023 - shift;
        }


        /// <summary>
        /// If the resulting Dimension == 1, then you can use this to get some info...
        /// </summary>
        public void Get1DHullInfo(out Vector2d origin, out Vector2d direction)
        {
            origin = mLineOrigin;
            direction = mLineDirection;
        }


        /// <summary>
        /// Extract convex hull polygon from input points
        /// </summary>
        public Polygon2d GetHullPolygon()
        {
            if (mIndices == null)
                return null;

            Polygon2d poly = new Polygon2d();
            for (int i = 0; i < mIndices.Length; ++i)
                poly.AppendVertex(mVertices[mIndices[i]]);

            return poly;
        }



        //ConvexHull1<double>* GetConvexHull1()
        //{
        //    assertion(mDimension == 1, "The dimension must be 1\n");
        //    if (mDimension != 1) {
        //        return 0;
        //    }

        //    double* projection = new1<double>(mNumVertices);
        //    for (int i = 0; i < mNumVertices; ++i) {
        //        Vector2d diff = mVertices[i] - mLineOrigin;
        //        projection[i] = mLineDirection.Dot(diff);
        //    }

        //    return new ConvexHull1<double>(mNumVertices, projection, mEpsilon, true,
        //        mQueryType);
        //}

        bool Update(ref Edge hull, int i)
        {
            // Locate an edge visible to the input point (if possible).
            Edge visible = null;
            Edge current = hull;
            do {
                if (current.GetSign(i, mQuery) > 0) {
                    visible = current;
                    break;
                }

                current = current.E1;
            }
            while (current != hull);

            if (visible == null) {
                // The point is inside the current hull; nothing to do.
                return true;
            }

            // Remove the visible edges.
            Edge adj0 = visible.E0;
            Debug.Assert(adj0 != null); // "Expecting nonnull adjacent\n");
            if (adj0 == null) {
                return false;
            }

            Edge adj1 = visible.E1;
            Debug.Assert(adj1 != null); // "Expecting nonnull adjacent\n");
            if (adj1 == null) {
                return false;
            }

            visible.DeleteSelf();

            while (adj0.GetSign(i, mQuery) > 0) {
                hull = adj0;
                adj0 = adj0.E0;
                Debug.Assert(adj0 != null); // "Expecting nonnull adjacent\n");
                if (adj0 == null) {
                    return false;
                }

                adj0.E1.DeleteSelf();
            }

            while (adj1.GetSign(i, mQuery) > 0) {
                hull = adj1;
                adj1 = adj1.E1;
                Debug.Assert(adj1 != null); // "Expecting nonnull adjacent\n");
                if (adj1 == null) {
                    return false;
                }

                adj1.E0.DeleteSelf();
            }

            // Insert the new edges formed by the input point and the end points of
            // the polyline of invisible edges.
            Edge edge0 = new Edge(adj0.V[1], i);
            Edge edge1 = new Edge(i, adj1.V[0]);
            edge0.Insert(adj0, edge1);
            edge1.Insert(edge0, adj1);
            hull = edge0;

            return true;
        }




        // Query2d.ToLine (+1: right of the line v0 to v1) with the exact sign
        sealed class Query2Exact : Query2d
        {
            public Query2Exact(IList<Vector2d> vertices) : base(vertices) { }

            public override int ToLine(ref Vector2d test, int v0, int v1) => -ExactPredicates.Orient2d(mVertices[v0], mVertices[v1], test);
        }

        /// <summary>
        /// Internal class that represents edge of hull, and neighbours
        /// </summary>
        protected class Edge {
            public Vector2i V;
            public Edge E0;
            public Edge E1;
            public int Sign;
            public int Time;

            public Edge(int v0, int v1) {
                Sign = 0;
                Time = -1;
                V[0] = v0;
                V[1] = v1;
                E0 = null;
                E1 = null;
            }

            public int GetSign(int i, Query2 query) {
                if (i != Time) {
                    Time = i;
                    Sign = query.ToLine(i, V[0], V[1]);
                }
                return Sign;
            }

            public void Insert(Edge adj0, Edge adj1) {
                adj0.E1 = this;
                adj1.E0 = this;
                E0 = adj0;
                E1 = adj1;
            }

            public void DeleteSelf() {
                if (E0 != null) 
                    E0.E1 = null;
                if (E1 != null) 
                    E1.E0 = null;
            }

            public void GetIndices(ref int numIndices, ref int[] indices) {
                // Count the number of edge vertices and allocate the index array.
                numIndices = 0;
                Edge current = this;
                do {
                    ++numIndices;
                    current = current.E1;
                } while (current != this);

                indices = new int[numIndices];

                // Fill the index array.
                numIndices = 0;
                current = this;
                do {
                    indices[numIndices] = current.V[0];
                    ++numIndices;
                    current = current.E1;
                } while (current != this);
            }


        };
    }
}
