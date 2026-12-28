using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{

    public class InPlaceIterativeCurveSmooth
    {
        DCurve3 _curve;
        public DCurve3 Curve {
            get { return _curve; }
            set { if (_curve != value) { _curve = value; } }
        }

        int _startRange;
        public int Start {
            get { return _startRange; }
            set { _startRange = value; }
        }

        int _endRange;
        public int End {
            get { return _endRange; }
            set { _endRange = value; }
        }

        float _alpha;
        public float Alpha {
            get { return _alpha; }
            set {
                if (float.IsNaN(value))
                    throw new ArgumentException("InPlaceIterativeCurveSmooth.Alpha: value must not be NaN", nameof(value));
                _alpha = MathUtil.Clamp(value, 0.0f, 1.0f);
            }
        }

        public InPlaceIterativeCurveSmooth()
        {
            Start = End = -1;
            Alpha = 0.25f;
        }
        public InPlaceIterativeCurveSmooth(DCurve3 curve, float alpha = 0.25f)
        {
            Curve = curve;
            Start = 0;
            End = Curve.VertexCount;
            Alpha = alpha;
        }


        public void UpdateDeformation(int nIterations = 1)
        {
            if (Curve.Closed)
                UpdateDeformation_Closed(nIterations);
            else
                UpdateDeformation_Open(nIterations);
        }


        public void UpdateDeformation_Closed(int nIterations = 1)
        {
            if (Start < 0 || Start > Curve.VertexCount || End > Curve.VertexCount)
                throw new ArgumentOutOfRangeException("InPlaceIterativeCurveSmooth.UpdateDeformation: range is invalid");

            int N = Curve.VertexCount;
            for (int iter = 0; iter < nIterations; ++iter) {
                for (int ii = Start; ii < End; ++ii) {
                    int i = (ii % N);
                    int iPrev = (ii == 0) ? N - 1 : ii - 1;
                    int iNext = (ii + 1) % N;
                    Vector3d prev = Curve[iPrev], next = Curve[iNext];
                    Vector3d c = (prev + next) * 0.5f;
                    Curve[i] = (1 - (double)Alpha) * Curve[i] + (double)Alpha * c;
                }
            }
        }


        public void UpdateDeformation_Open(int nIterations = 1)
        {
            if (Start < 0 || Start > Curve.VertexCount || End > Curve.VertexCount)
                throw new ArgumentOutOfRangeException("InPlaceIterativeCurveSmooth.UpdateDeformation: range is invalid");

            for (int iter = 0; iter < nIterations; ++iter) {
                for (int i = Start; i <= End; ++i) {
                    if (i == 0 || i >= Curve.VertexCount - 1)
                        continue;

                    Vector3d prev = Curve[i - 1], next = Curve[i + 1];
                    Vector3d c = (prev + next) * 0.5f;
                    Curve[i] = (1 - (double)Alpha) * Curve[i] + (double)Alpha * c;
                }
            }
        }

    }









    public class ArcLengthSoftTranslation
    {
        DCurve3 _curve;
        public DCurve3 Curve {
            get { return _curve; }
            set { if (_curve != value) { _curve = value; invalidate_roi(); } }
        }

        // handle is position of deformation handle
        //  (but currently we are finding nearest vertex to this anyway...)
        Vector3d _handle;
        public Vector3d Handle {
            get { return _handle; }
            set { if (_handle != value) { _handle = value; invalidate_roi(); } }
        }

        // arclength in either direction along curve, from handle, over which deformation falls off
        // (on a closed curve both directions go on across the first vertex; where they meet, the shorter way counts)
        double _arcradius;
        public double ArcRadius {
            get { return _arcradius; }
            set { if (_arcradius != value) { _arcradius = value; invalidate_roi(); } }
        }

        // weight function applied over falloff region. currently linear!
        Func<double, double, double> _weightfunc;
        public Func<double, double, double> WeightFunc
        {
            get { return _weightfunc; }
            set { if (_weightfunc != value) { _weightfunc = value; invalidate_roi(); } }
        }
            
        public int[] roi_index;
        public double[] roi_weights;
        public Vector3d[] start_positions;
        bool roi_valid;
        int curve_timestamp;

        public ArcLengthSoftTranslation()
        {
            Handle = Vector3d.Zero;
            ArcRadius = 1.0f;
            WeightFunc = (d, r) => { return MathUtil.WyvillFalloff01(MathUtil.Clamp(d / r, 0.0, 1.0)); }; 
            roi_valid = false;
        }



        Vector3d start_handle;

        public void BeginDeformation()
        {
            UpdateROI(-1);      // will be ignored if you called this yourself first
            start_handle = Handle;

            if (start_positions == null || start_positions.Length != roi_index.Length)
                start_positions = new Vector3d[roi_index.Length];
            for (int i = 0; i < roi_index.Length; ++i)
                start_positions[i] = Curve.GetVertex(roi_index[i]);
        }

        public void UpdateDeformation(Vector3d newHandlePos)
        {
            Vector3d dv = newHandlePos - start_handle;
            for ( int i = 0; i < roi_index.Length; ++i ) {
                Vector3d vNew = start_positions[i] + roi_weights[i] * dv;
                Curve.SetVertex(roi_index[i], vNew);
            }
        }

        public void EndDeformation()
        {
            // do nothing
        }




        void invalidate_roi() {
            roi_valid = false;
        }

        bool check_roi_valid() {
            if (roi_valid == false)
                return false;
            if (Curve.Timestamp != curve_timestamp)
                return false;
            return true;
        }

        public void UpdateROI(int nNearVertexHint = -1)
        {
            if (check_roi_valid())
                return;

            int N = Curve.VertexCount;
            if (N == 0) {
                roi_index = Array.Empty<int>();
                roi_weights = Array.Empty<double>();
                roi_valid = true;
                curve_timestamp = Curve.Timestamp;
                return;
            }

            int iStart = nNearVertexHint;
            if ( nNearVertexHint < 0 ) {
                iStart = CurveUtils.FindNearestIndex(Curve, Handle);
            }

            List<int> index = new List<int>() { iStart };
            List<double> weights = new List<double>() { WeightFunc(0, ArcRadius) };

            // walk forward and backward. A closed curve goes on across vertex 0: the vertices up to half of its length are
            // reached forward, the others backward, so that each one is reached once, on the shorter way
            int nForward = N - 1 - iStart, nBack = iStart;
            if (Curve.Closed) {
                double half = Curve.ArcLength / 2, sum = 0;
                nForward = 0;
                while (nForward < N - 1) {
                    int i = (iStart + nForward) % N;
                    sum += (Curve.GetVertex((i + 1) % N) - Curve.GetVertex(i)).Length;
                    if (sum > half)
                        break;
                    nForward++;
                }
                nBack = N - 1 - nForward;
            }
            append_roi(iStart, 1, nForward, index, weights);
            append_roi(iStart, -1, nBack, index, weights);

            roi_index = index.ToArray();
            roi_weights = weights.ToArray();
            roi_valid = true;
            curve_timestamp = Curve.Timestamp;
        }

        // append up to nMax vertices after iStart in direction step (1 or -1) that are closer than ArcRadius along the curve
        void append_roi(int iStart, int step, int nMax, List<int> index, List<double> weights)
        {
            int N = Curve.VertexCount;
            double sum = 0;
            for (int k = 0, prev = iStart; k < nMax; ++k) {
                int i = (prev + step + N) % N;
                sum += (Curve.GetVertex(i) - Curve.GetVertex(prev)).Length;
                if ((sum < ArcRadius) == false)
                    break;
                index.Add(i);
                weights.Add(WeightFunc(sum, ArcRadius));
                prev = i;
            }
        }

    }
}
