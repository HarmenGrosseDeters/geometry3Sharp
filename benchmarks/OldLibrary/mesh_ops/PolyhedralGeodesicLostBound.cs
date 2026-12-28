// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    public sealed partial class PolyhedralGeodesicDistance
    {
        // A window that arrives at a vertex v with a value above dist[v] is rejected, and its Cover is forgotten there. If it was the one that covers v, dist[v] is too long by more than cov[v], and so
        // is everything that v's own windows reach (GEODESICS_PROOFS.md A.18, #3626 and #2244). So it is counted after the run, from the windows that are left:
        // `lost` is how far a distance can be above the true one beyond the largest cov.
        double lost;                                            // (in the unit scale)
        internal double LostBound => Up(lost);                  // (for the tests)
        internal int LostRounds { get; set; } = 32;             // (for the tests: 0 takes the sum over all vertices)
        internal bool LostBoundSummed { get; private set; }     // (for the tests: the rounds did not settle)
        internal bool CountLost { get; set; } = true;           // (for the tests: false is the state before #3626)

        // one way for a loss to pass on: a window of the vertex From, or its edge, offered To a value; Extra is what its Cover says beyond the bound that To passes on (or, if To never emits, beyond cov)
        readonly struct Offer { public readonly int From, To; public readonly double Extra; public Offer(int from, int to, double extra) { From = from; To = to; Extra = extra; } }

        double FindLost()
        {
            LostBoundSummed = false;
            int n = dist.Length;
            var offers = new List<Offer>();
            for (int i = 0; i < wcount; ++i) {
                ref Window w = ref W(i);
                if (!(w.B1 > w.B0)) continue;
                bool pending = w.Side >= 0; int side = pending ? w.Side : ~w.Side, e = side >> 1; double L = elen[e];
                if (w.B0 <= EP(w, 0, L)) AddOffer(offers, w.Origin, edgeA[e], FAt(w, 0), w.Cover);
                if (w.B1 >= L - EP(w, L, L)) AddOffer(offers, w.Origin, edgeB[e], FAt(w, L), w.Cover);
                if (!pending && ReachesCorner(in w, side, out double value)) AddOffer(offers, w.Origin, sideOpp[side], value, w.Cover);
            }
            for (int v = 0; v < n; ++v)
                if (HasEmitted(v)) foreach (int nb in Mesh.VtxVerticesItr(v)) AddOffer(offers, v, nb, dist[v] + Len(v, nb), sent[v] + fan[v] + EdgeSlack * cEps);

            // the loss of a vertex that emits, beyond what its windows carry. Along a shortest path the vertices follow each other with rising distance, so one round in that order nearly settles it
            var loss = new double[n];
            for (int v = 0; v < n; ++v) if (HasEmitted(v)) loss[v] = Math.Max(0, ExactInterval.Up(cov[v] - sent[v]));
            offers.Sort((a, b) => dist[a.From] != dist[b.From] ? dist[a.From].CompareTo(dist[b.From]) : a.From != b.From ? a.From.CompareTo(b.From) : a.To != b.To ? a.To.CompareTo(b.To) : a.Extra.CompareTo(b.Extra));
            bool changed = true;
            for (int round = 0; changed && round < LostRounds; ++round) {
                changed = false;
                foreach (Offer o in offers) {
                    if (kind[o.To] != 1) continue;
                    double x = ExactInterval.Up(loss[o.From] + o.Extra);
                    if (x > loss[o.To] && CanPrecede(o.From, o.To, loss[o.From])) { loss[o.To] = x; changed = true; }
                }
            }
            if (changed) { double all = SumOfLosses(offers); for (int v = 0; v < n; ++v) loss[v] = all; CompareReserve(loss); return all; }
            CompareReserve(loss);

            double worst = 0;
            foreach (double x in loss) worst = Math.Max(worst, x);
            foreach (Offer o in offers) if (kind[o.To] != 1 && CanPrecede(o.From, o.To, loss[o.From])) worst = Math.Max(worst, ExactInterval.Up(loss[o.From] + o.Extra));
            return worst;
        }

        // ---- the reserve of the pruning (A.18, "The near tie")
        // A window of v carries a Cover that is short by the loss of v. So the pruning drops it only where it is worse by a reserve more: twice the loss of v known by then, and a little for one that
        // shows later. After the run the final losses are compared with the smallest reserve a window of v was cut with. Where one is larger, the run is repeated with the losses known from the start

        internal const double LeastReserve = 1e-10;             // of the extent
        internal bool UseReserve { get; set; } = true;          // (for the tests)
        internal int MostRepeats { get; set; } = 2;              // (for the tests)
        internal long NotedCuts { get; private set; }           // (for the tests)
        internal double[] PlantedError { get; set; }            // (for the tests: per vertex, of the extent: every value offered to the vertex is too long by this, and its own bound does not say so)
        internal int OpenLosses { get; private set; }           // vertices with a loss above the reserve in the last run
        internal int RepeatedRuns { get; private set; }         // (diagnostics)
        double[] lossSoFar, cutWithin, lossBefore, lossFound;

        void StartReserve(int n)
        {
            lossSoFar = lossBefore != null ? (double[])lossBefore.Clone() : new double[n]; cutWithin = new double[n]; lossFound = null; OpenLosses = 0; NotedCuts = 0;
            for (int v = 0; v < n; ++v) cutWithin[v] = double.PositiveInfinity;
        }

        double Reserve(int origin) => UseReserve ? LeastReserve * extent + 2 * lossSoFar[origin] : 0;

        void NoteCut(int origin) { ++NotedCuts; double r = Reserve(origin); if (r < cutWithin[origin]) cutWithin[origin] = r; }

        // as an Offer: what a candidate for v shows about the loss of v, with the loss of its origin so far. (An estimate only: CompareReserve decides)
        void NoteLoss(int v, double d, double cover, int origin)
        {
            if (origin < 0 || !UseReserve) return;
            double x = lossSoFar[origin] + (cover - (d - dist[v])) - (HasEmitted(v) ? sent[v] : cov[v]);
            if (x > lossSoFar[v]) lossSoFar[v] = x;
        }

        void CompareReserve(double[] loss)
        {
            lossFound = loss;
            if (UseReserve) for (int v = 0; v < loss.Length; ++v) if (HasEmitted(v) && loss[v] > cutWithin[v]) ++OpenLosses;
        }

        // Ok runs with a loss above the reserve again, with the losses found. If such a run does not finish, the first one stands, and its error is not proven by its own bounds
        void CloseReserve(List<int> sourceVertices)
        {
            while (UseReserve && Status == PolyhedralGeodesicStatus.Ok && OpenLosses > 0 && RepeatedRuns < MostRepeats) RunAgain(sourceVertices, lossFound);
            if (RepeatedRuns > 0 && Status != PolyhedralGeodesicStatus.Ok && Status != PolyhedralGeodesicStatus.Cancelled) RunAgain(sourceVertices, null);
        }

        void RunAgain(List<int> sourceVertices, double[] losses)
        {
            ForgetRun(Mesh.MaxVertexID); EmissionLog?.Clear(); JoinLog?.Clear();
            lossBefore = losses; ++RepeatedRuns; Status = Run(sourceVertices);
        }

        bool HasEmitted(int v) => kind[v] == 1 && emitted[v] < double.PositiveInfinity;

        // (Extra below -BoundLimit of the extent: no loss that matters reaches To this way; larger ones are refused as a whole)
        void AddOffer(List<Offer> offers, int from, int to, double value, double cover)
        {
            if (from == to || !(dist[to] <= maxDistU) || !(value <= maxDistU)) return;
            double extra = ExactInterval.Up(ExactInterval.Up(cover - ExactInterval.Down(value - dist[to])) - (HasEmitted(to) ? sent[to] : cov[to]));
            if (extra > -BoundLimit * extent) offers.Add(new Offer(from, to, extra));
        }

        // as in Propagate: the ray from the window's origin to the third corner of the triangle behind its edge crosses the edge inside the window
        bool ReachesCorner(in Window w, int side, out double value)
        {
            double cx = sideCx[side], cy = sideCy[side], sx = w.Sx, sy = Math.Min(w.Sy, 0), xc = CrossingToCorner(sx, sy, cx, cy), E = EP(w, xc, elen[side >> 1]);
            value = w.Sigma + Hyp(cx - sx, cy - sy);
            return xc >= w.B0 - E && xc <= w.B1 + E;
        }

        // whether a shortest path to `to` can pass `from` first: then d(from) + |from to| <= d(to). d(from) is at least dist - sent - loss, d(to) at most `upper`
        bool CanPrecede(int from, int to, double loss) => dist[from] - sent[from] - loss + Len(from, to) * (1 - 8 * Eps) <= upper[to] * (1 + 4 * Eps) + cEps;

        // next to needles two vertices closer than their errors can seem to pass a loss back and forth, without end. A shortest path visits each vertex once, so all the losses along it are at most
        // the sum over the vertices
        double SumOfLosses(List<Offer> offers)
        {
            LostBoundSummed = true;
            var own = new double[dist.Length]; double last = 0, sum = 0;
            for (int v = 0; v < own.Length; ++v) if (HasEmitted(v)) own[v] = Math.Max(0, ExactInterval.Up(cov[v] - sent[v]));
            foreach (Offer o in offers) if (kind[o.To] == 1) own[o.To] = Math.Max(own[o.To], o.Extra); else last = Math.Max(last, o.Extra);
            foreach (double x in own) sum = ExactInterval.Up(sum + x);
            return ExactInterval.Up(sum + last);
        }

        double proofError;                                      // how far a reported distance can be from the true one by the bounds of the second attempt; infinite without them

        void NoteProof(PolyhedralGeodesicCheck check, PolyhedralGeodesicFrame frame)
        {
            double worst = 0;
            foreach (int v in Mesh.VertexIndices())
                if (frame.InPart[v] && !double.IsNaN(Distance[v])) worst = Math.Max(worst, ErrorBetween(dist[v], check.Lower[v], check.Upper[v]));
            proofError = double.IsNaN(worst) ? double.PositiveInfinity : worst;
        }

        internal static double ErrorBetween(double d, double lower, double upper) => ExactInterval.Up(Math.Max(d - lower, upper - d));

        internal bool FirstRunIsUncertain => OpenLosses > 0 || Down(MaxErrorBound) + lost > BoundLimit * extent;

        // The error stated for a first run: its own bound and what was lost, or less where the second attempt has bounds. Never above BoundLimit of the extent: where neither shows that,
        // the limit is stated (only next to needle triangles; in no run compared with proven distances was the error above the run's own bound since #3424)
        internal static double StatedError(double own, double lost, double proof, double limit) => Math.Max(own, Math.Min(Math.Min(ExactInterval.Up(own + lost), proof), limit));
    }
}
