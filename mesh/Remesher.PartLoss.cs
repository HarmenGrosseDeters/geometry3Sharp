using System;

namespace g3
{
    public partial class Remesher
    {
        // what the passes left of each connected part, measured with the signs of the closed components (compute_component_signs), so it costs one more sum per pass
        sealed class PartLoss
        {
            public const int NoPart = -1, SeveralParts = -2;
            public int[] PartOf;        // per vertex id: the part it comes from. A split gives its new vertex the part of the edge; collapses and flips stay within a part
            public double[] Whole;      // per part: its volume (closed) or area (with a border) at the start; 0: not measured
            public double[] Now;        // the same after the last pass
            public bool[] Closed;
            public int NotMeasured;

            public PartLoss Copy()
            {
                return new PartLoss() { PartOf = (int[])PartOf.Clone(), Whole = Whole, Now = (double[])Now.Clone(), Closed = Closed, NotMeasured = NotMeasured };
            }

            int part_of(int v) => v < PartOf.Length ? PartOf[v] : NoPart;

            // (vNew can be the id of a vertex that a collapse removed, also from another part)
            public void AddVertex(int vNew, int a, int b, int c)
            {
                int part = part_of(a) >= 0 ? part_of(a) : part_of(b) >= 0 ? part_of(b) : part_of(c);
                int n = PartOf.Length;
                if (vNew >= n) {
                    Array.Resize(ref PartOf, Math.Max(vNew + 1, 2 * n));
                    for (int v = n; v < PartOf.Length; ++v)
                        PartOf[v] = NoPart;
                }
                PartOf[vNew] = Math.Max(part, NoPart);
            }

            // root: per triangle id the lowest triangle of its component, -1 for no triangle. Per root: isOpen, 6 * volume (closed components only), 2 * area
            public static PartLoss Start(DMesh3 mesh, int[] root, bool[] isOpen, double[] volume, double[] area)
            {
                DVector<int> tris = mesh.TrianglesBuffer;
                int count = 0;
                int[] number = new int[root.Length];
                for (int t = 0; t < root.Length; ++t)
                    if (root[t] == t)
                        number[t] = count++;
                var p = new PartLoss() { PartOf = new int[mesh.MaxVertexID], Whole = new double[count], Closed = new bool[count] };
                for (int v = 0; v < p.PartOf.Length; ++v)
                    p.PartOf[v] = NoPart;
                for (int t = 0; t < root.Length; ++t) {
                    if (root[t] < 0)
                        continue;
                    int part = number[root[t]];
                    for (int k = 0; k < 3; ++k) {
                        int v = tris[3 * t + k];
                        p.PartOf[v] = p.PartOf[v] == NoPart || p.PartOf[v] == part ? part : SeveralParts;
                    }
                }
                bool[] ownVertex = new bool[count];     // (without one nothing of the result can be told to be this part)
                foreach (int part in p.PartOf)
                    if (part >= 0)
                        ownVertex[part] = true;
                for (int t = 0; t < root.Length; ++t) {
                    if (root[t] != t)
                        continue;
                    int part = number[t];
                    p.Closed[part] = isOpen[t] == false;
                    // (a closed part without a volume, eg a sheet with two sides: only rounding noise, as for the signs)
                    double V = volume[t] / 6, A = area[t] / 2;
                    double whole = isOpen[t] ? area[t] : Math.Abs(V) > 1e-9 * A * Math.Sqrt(A) ? volume[t] : 0;
                    if (ownVertex[part] && Math.Abs(whole) > 0 && MathUtil.IsFinite(whole))
                        p.Whole[part] = whole;
                    else
                        p.NotMeasured++;
                }
                p.Now = (double[])p.Whole.Clone();
                return p;
            }

            // a component belongs to the part that most of its corners come from (a collapse can keep a vertex that another part touches)
            public void Measure(DMesh3 mesh, int[] root, bool[] isOpen, double[] volume, double[] area)
            {
                DVector<int> tris = mesh.TrianglesBuffer;
                int[] part = new int[root.Length], votes = new int[root.Length];
                for (int t = 0; t < root.Length; ++t) {
                    int r = root[t];
                    if (r < 0)
                        continue;
                    for (int k = 0; k < 3; ++k) {
                        int p = part_of(tris[3 * t + k]);
                        if (p < 0)
                            continue;
                        if (votes[r] == 0) { part[r] = p; votes[r] = 1; }
                        else votes[r] += part[r] == p ? 1 : -1;
                    }
                }
                Now = new double[Whole.Length];
                for (int r = 0; r < root.Length; ++r)
                    if (root[r] == r && votes[r] > 0)
                        Now[part[r]] += Closed[part[r]] == false ? area[r] : isOpen[r] ? 0 : volume[r];
            }

            public void Summary(ref int lost, ref double worstVolume, ref double worstArea)
            {
                for (int i = 0; i < Whole.Length; ++i) {
                    if (Whole[i] == 0)
                        continue;
                    double ratio = Now[i] / Whole[i];
                    if (!(Math.Abs(ratio - 1) <= gs.RemeshLoss.MaxVolumeChange))
                        lost++;
                    if (Closed[i]) worstVolume = worse(worstVolume, ratio);
                    else worstArea = worse(worstArea, ratio);
                }
            }

            static double worse(double a, double b) => double.IsNaN(a) || !(Math.Abs(b - 1) <= Math.Abs(a - 1)) ? b : a;
        }

        PartLoss partLoss;              // null before the first pass
        int partLossTimestamp;          // valid while the mesh is as the last pass left it
        // what was lost before the mesh was changed by the caller between two passes (or by a cancelled pass), after which the parts are taken anew
        (int Lost, int NotMeasured, double Volume, double Area) partLossBefore = (0, 0, double.NaN, double.NaN);

        private protected bool part_loss_is_current() => partLoss != null && partLossTimestamp == mesh.Timestamp;

        // operations outside of a guarded pass that ProcessEdge tracked (RemesherPro.FastSplitIteration): the parts stay valid
        private protected void keep_part_loss() { partLossTimestamp = mesh.Timestamp; }

        void begin_part_loss()
        {
            if (partLoss != null && partLossTimestamp != mesh.Timestamp) {
                partLossBefore = (PartsLost, PartsNotMeasured, WorstPartVolumeRatio, WorstPartAreaRatio);
                partLoss = null;
            }
        }

        (int Lost, double Volume, double Area) part_loss_now()
        {
            var (lost, _, volume, area) = partLossBefore;
            partLoss?.Summary(ref lost, ref volume, ref area);
            return (lost, volume, area);
        }

        /// <summary>
        /// status: the number of connected parts whose volume (closed parts) or area (parts with a border) after the passes so far differs by more than
        /// RemeshLoss.MaxVolumeChange (25 %) from that before the first one. ClosedVolumeRatio and OpenAreaRatio are one number for the whole mesh, which a small part
        /// beside a large one hardly changes; this is counted for each part. WorstPartVolumeRatio and WorstPartAreaRatio say how much. To keep such parts use
        /// GuardedRemesh.Remesh, or a shorter edge length.
        /// Not every counted part is a fault: folds and noise that are smoothed away take area with them, and the volume of a part that crosses itself changes when the
        /// crossing goes (GuardedRemesh tests for that, this does not). After a change of the mesh by the caller between two passes the parts are taken anew, and what
        /// was lost before is added. 0 with RejectInvertingPasses off: nothing is measured then
        /// </summary>
        public int PartsLost { get { return part_loss_now().Lost; } }

        /// <summary> status: the parts that PartsLost cannot compare: closed ones without a volume, or all vertices shared with other parts </summary>
        public int PartsNotMeasured { get { return partLossBefore.NotMeasured + (partLoss?.NotMeasured ?? 0); } }

        /// <summary> status: volume after the passes so far / volume before, for the closed part where it changed most (PartsLost); NaN: no pass yet or no such part </summary>
        public double WorstPartVolumeRatio { get { return part_loss_now().Volume; } }

        /// <summary> status: area after the passes so far / area before, for the part with a border where it changed most (PartsLost); NaN: no pass yet or no such part </summary>
        public double WorstPartAreaRatio { get { return part_loss_now().Area; } }
    }
}
