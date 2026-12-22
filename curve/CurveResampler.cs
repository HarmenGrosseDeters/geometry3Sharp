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




        // will return null if no edges need to be split!
        public List<Vector3d> SplitCollapseResample(ISampledCurve3d curve, double fMaxEdgeLen, double fMinEdgeLen)
        {
            double fMaxSqr = fMaxEdgeLen * fMaxEdgeLen;
            double fMinSqr = fMinEdgeLen * fMinEdgeLen;

            int N = curve.VertexCount;
            int NE = (curve.Closed) ? N : N - 1;        // number of edges
            if (lengths == null || lengths.Length < NE)
                lengths = new double[NE];
            bool bFoundSplit = false;
            bool bFoundCollapse = false;
            for (int i = 0; i < NE; ++i) {
                lengths[i] = curve.GetVertex(i).DistanceSquared(curve.GetVertex((i + 1) % N));
                if (lengths[i] > fMaxSqr)
                    bFoundSplit = true;
                else if (lengths[i] < fMinSqr)
                    bFoundCollapse = true;
            }
            if (bFoundSplit == false && bFoundCollapse == false)
                return null;


            List<Vector3d> vNew = new List<Vector3d>();
            Vector3d prev = curve.GetVertex(0);
            vNew.Add(prev);
            double collapse_accum = 0;
            for (int i = 0; i < NE; ++i) {
                Vector3d next = curve.GetVertex((i + 1) % N);
                bool bClosingEdge = (curve.Closed && i == NE - 1);     // next is vertex 0, already in vNew

                // accumulate collapsed edges. if we accumulate past min-edge length,
                // then need to drop a vertex
                if (lengths[i] < fMinSqr) {   
                    collapse_accum += Math.Sqrt(lengths[i]);
                    if ( collapse_accum > fMinEdgeLen ) {
                        collapse_accum = 0;
                        if (bClosingEdge == false)
                            vNew.Add(next);
                    }
                    prev = next;
                    continue;
                }

                // if we have been accumulating collapses, then we need to
                // drop a new vertex  (todo: is this right? shouldn't we just
                //   continue from previous?)
                if ( collapse_accum > 0 ) {
                    vNew.Add(prev);
                    collapse_accum = 0;
                }

                // split edge if it is too long
                if (lengths[i] > fMaxSqr) {
                    double fLen = Math.Sqrt(lengths[i]);
                    int nSteps = MathUtil.ToIntSaturating(fLen / fMaxEdgeLen) + 1;
                    for (int k = 1; k < nSteps; ++k) {
                        double t = (double)k / (double)nSteps;
                        Vector3d mid = Vector3d.Lerp(prev, next, t);
                        vNew.Add(mid);
                    }
                }
                if (bClosingEdge == false)
                    vNew.Add(next);
                prev = next;
            }

            // an open curve keeps its end: a collapsed tail replaces the last interior vertex by the end
            if (curve.Closed == false && vNew[vNew.Count - 1] != prev) {
                if (vNew.Count > 1 && vNew[vNew.Count - 1].DistanceSquared(prev) < fMinSqr
                        && vNew[vNew.Count - 2].DistanceSquared(prev) <= fMaxSqr)
                    vNew[vNew.Count - 1] = prev;
                else
                    vNew.Add(prev);
            }

            // a loop shorter than about 3 min-edges collapses to a point or a back-and-forth segment
            if (curve.Closed && vNew.Count < 3 && N >= 3)
                return SpanningTriangle(curve);

            return vNew;
        }


        /// <summary>
        /// Three vertices of a curve with at least three, in curve order: the first, the farthest from it,
        /// and the farthest from the line through those two
        /// </summary>
        internal static List<Vector3d> SpanningTriangle(ISampledCurve3d curve)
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
            return new List<Vector3d>() { a, curve.GetVertex(Math.Min(ib, ic)), curve.GetVertex(Math.Max(ib, ic)) };
        }



    }
}
