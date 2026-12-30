using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    public class CurveResampler
    {

        double[] lengths;

        // will return null if no edges need to be split!
        public List<Vector3d> SplitResample(ISampledCurve3d curve, double fMaxEdgeLen)
        {
            double fMaxSqr = fMaxEdgeLen * fMaxEdgeLen;

            int N = curve.VertexCount;
            if (N < 2)
                return null;
            int NE = (curve.Closed) ? N : N - 1;        // number of edges
            if (lengths == null || lengths.Length < NE )
                lengths = new double[NE];
            bool bFoundSplit = false;
            for (int i = 0; i < NE; ++i) {
                lengths[i] = curve.GetVertex(i).DistanceSquared(curve.GetVertex((i + 1) % N));
                if (lengths[i] > fMaxSqr)
                    bFoundSplit = true;
            }
            if (!bFoundSplit)
                return null;


            List<Vector3d> vNew = new List<Vector3d>();
            Vector3d prev = curve.GetVertex(0);
            vNew.Add(prev);
            for ( int i = 0; i < NE; ++i ) {
                Vector3d next = curve.GetVertex((i + 1) % N);
                bool bClosingEdge = (curve.Closed && i == NE - 1);     // next is vertex 0, already in vNew

                if (lengths[i] > fMaxSqr) {
                    double fLen = Math.Sqrt(lengths[i]);
                    int nSteps = MathUtil.ToIntSaturating(fLen / fMaxEdgeLen) + 1;
                    for ( int k = 1; k < nSteps; ++k ) {
                        double t = (double)k / (double)nSteps;
                        Vector3d mid = Vector3d.Lerp(prev, next, t);
                        vNew.Add(mid);
                    }
                }
                if (bClosingEdge == false)
                    vNew.Add(next);
                prev = next;
            }

            return vNew;
        }




        /// <summary>
        /// Splits the edges longer than fMaxEdgeLen and leaves out vertices, so that no edge of the result is shorter than fMinEdgeLen (or than half of fMaxEdgeLen, if
        /// that is smaller). A vertex is left out if it is nearer than fMinEdgeLen to the last one that is kept; an open curve keeps its two ends. The result passes each
        /// vertex of the curve within twice fMinEdgeLen. A closed curve with three vertices or more keeps at least three, and an open one that ends where it starts a third
        /// one, however short the edges are; the only edge of an open curve can be short too. Returns null if no edge of the curve is too long or too short; a result
        /// with such a short edge is not null if it is resampled again. A limit fMinEdgeLen of 0 or less leaves out nothing.
        /// </summary>
        public List<Vector3d> SplitCollapseResample(ISampledCurve3d curve, double fMaxEdgeLen, double fMinEdgeLen)
        {
            double fMaxSqr = fMaxEdgeLen * fMaxEdgeLen;
            double fMinSqr = (fMinEdgeLen > 0) ? fMinEdgeLen * fMinEdgeLen : 0;

            int N = curve.VertexCount;
            if (N < 2)
                return null;
            int NE = (curve.Closed) ? N : N - 1;        // number of edges
            bool bFound = false;
            for (int i = 0; i < NE && bFound == false; ++i) {
                double fLenSqr = curve.GetVertex(i).DistanceSquared(curve.GetVertex((i + 1) % N));
                bFound = fLenSqr > fMaxSqr || fLenSqr < fMinSqr;
            }
            if (bFound == false)
                return null;

            bool bSpanning = false;
            List<Vector3d> vKept = new List<Vector3d>() { curve.GetVertex(0) };
            for (int i = 1; i < ((curve.Closed) ? N : N - 1); ++i) {
                Vector3d next = curve.GetVertex(i);
                if (!(vKept[vKept.Count - 1].DistanceSquared(next) < fMinSqr))
                    vKept.Add(next);
            }

            // the end of an open curve, or the start of a closed one, replaces the vertices that are too near to it
            Vector3d end = curve.GetVertex((curve.Closed) ? 0 : N - 1);
            while (vKept.Count > 1 && vKept[vKept.Count - 1].DistanceSquared(end) < fMinSqr)
                vKept.RemoveAt(vKept.Count - 1);
            if (curve.Closed == false) {
                if (vKept.Count == 1 && vKept[0] == end && N > 2)
                    vKept.Add(curve.GetVertex(SpanningVertices(curve).b));
                vKept.Add(end);
            } else if (vKept.Count < 3 && N >= 3) {
                // a loop shorter than about 3 min-edges collapses to a point or a back-and-forth segment
                vKept = SpanningTriangle(curve);
                bSpanning = true;
            }

            List<Vector3d> vNew = new List<Vector3d>();
            for (int i = 0; i < vKept.Count; ++i) {
                vNew.Add(vKept[i]);
                if (i + 1 < vKept.Count || curve.Closed)
                    append_split(vNew, vKept[(i + 1) % vKept.Count], fMaxEdgeLen);
            }
            // (a loop with only two places: one of them is in the triangle twice)
            for (int i = vNew.Count - 1; i >= 0 && bSpanning && vNew.Count > 3; --i) {
                if (vNew[i] == vNew[(i + 1) % vNew.Count])
                    vNew.RemoveAt(i);
            }
            return vNew;
        }


        // the points between the last one of the list and next, if that edge is too long
        static void append_split(List<Vector3d> vertices, Vector3d next, double fMaxEdgeLen)
        {
            Vector3d prev = vertices[vertices.Count - 1];
            double fLenSqr = prev.DistanceSquared(next);
            if (fLenSqr > fMaxEdgeLen * fMaxEdgeLen) {
                int nSteps = MathUtil.ToIntSaturating(Math.Sqrt(fLenSqr) / fMaxEdgeLen) + 1;
                for (int k = 1; k < nSteps; ++k)
                    vertices.Add(Vector3d.Lerp(prev, next, (double)k / (double)nSteps));
            }
        }


        /// <summary>
        /// Three vertices of a curve with at least three, in curve order: the first, the farthest from it,
        /// and the farthest from the line through those two
        /// </summary>
        internal static List<Vector3d> SpanningTriangle(ISampledCurve3d curve)
        {
            Index3i v = SpanningVertices(curve);
            return new List<Vector3d>() { curve.GetVertex(v.a), curve.GetVertex(Math.Min(v.b, v.c)), curve.GetVertex(Math.Max(v.b, v.c)) };
        }

        /// <summary> the first vertex, the farthest from it, and the farthest from the line through those two (curves with at least three vertices) </summary>
        internal static Index3i SpanningVertices(ISampledCurve3d curve)
        {
            int N = curve.VertexCount;
            Vector3d a = curve.GetVertex(0);
            int ib = 1;
            for (int i = 2; i < N; ++i) {
                if (curve.GetVertex(i).DistanceSquared(a) > curve.GetVertex(ib).DistanceSquared(a))
                    ib = i;
            }
            Vector3d ab = curve.GetVertex(ib) - a;
            int ic = (ib == 1) ? 2 : 1;
            for (int i = 1; i < N; ++i) {
                if (i != ib && (curve.GetVertex(i) - a).Cross(ab).LengthSquared > (curve.GetVertex(ic) - a).Cross(ab).LengthSquared)
                    ic = i;
            }
            return new Index3i(0, ib, ic);
        }



    }
}
