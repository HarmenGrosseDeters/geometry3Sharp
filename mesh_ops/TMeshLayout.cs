// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>
    /// Exact rational number backed by BigInteger for seam parameters and exact checks
    /// along T-mesh arcs (rounding to double occurs only at final vertex emission).
    /// </summary>
    internal readonly struct ExactRat : IComparable<ExactRat>, IEquatable<ExactRat>
    {
        public readonly BigInteger Num;
        public readonly BigInteger Den; // always > 0, reduced with gcd(Num, Den) == 1

        public static readonly ExactRat Zero = new ExactRat(BigInteger.Zero, BigInteger.One);
        public static readonly ExactRat One = new ExactRat(BigInteger.One, BigInteger.One);

        public ExactRat(BigInteger num, BigInteger den)
        {
            if (den.IsZero) throw new DivideByZeroException("ExactRat denominator cannot be zero.");
            if (den.Sign < 0) { num = -num; den = -den; }
            if (num.IsZero) { Num = BigInteger.Zero; Den = BigInteger.One; return; }
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
            Num = num / g;
            Den = den / g;
        }

        public ExactRat(long num, long den) : this(new BigInteger(num), new BigInteger(den)) { }

        public static ExactRat operator +(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);

        public static ExactRat operator -(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);

        public static ExactRat operator *(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Num, a.Den * b.Den);

        public static ExactRat operator /(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den, a.Den * b.Num);

        public int CompareTo(ExactRat other)
            => (Num * other.Den).CompareTo(other.Num * Den);

        public bool Equals(ExactRat other)
            => Num.Equals(other.Num) && Den.Equals(other.Den);

        public override bool Equals(object obj) => obj is ExactRat r && Equals(r);
        public override int GetHashCode() => (Num.GetHashCode() * 397) ^ Den.GetHashCode();

        /// <summary>Final rounding to double at output emission only.</summary>
        public double ToDouble() => (double)Num / (double)Den;

        public override string ToString() => Den.IsOne ? Num.ToString() : (Num + "/" + Den);
    }

    /// <summary>Classification of a vertex in the coarse polygonal T-mesh layout.</summary>
    internal enum TMeshVertexKind
    {
        Interior = 0,
        Crease = 1,
        Corner = 2,
        Singularity = 3,
        TJunction = 4
    }

    /// <summary>Vertex of a coarse polygonal T-mesh layout.</summary>
    internal sealed class TMeshVertex
    {
        public int Id;
        public Vector3d Position;
        /// <summary>Vertex ID on the working DMesh3 (-1 for synthetic/abstract graph layouts).</summary>
        public int SourceVertexId = -1;
        public TMeshVertexKind Kind;
    }

    /// <summary>
    /// Undirected arc of the coarse polygonal T-mesh layout with exact integer subdivision count
    /// and optional ordered vertex chain along the working triangle mesh.
    /// Half-arc 2*Id runs V0 -> V1; half-arc 2*Id+1 runs V1 -> V0.
    /// </summary>
    internal sealed class TMeshArc
    {
        public int Id;
        public int V0;
        public int V1;
        /// <summary>Continuous arc length (in working units).</summary>
        public double Length;
        /// <summary>Hard lower bound on integer subdivision count (&gt;= 1).</summary>
        public int MinCount = 1;
        /// <summary>Optional hard upper bound (0 means unbounded).</summary>
        public int MaxCount;
        /// <summary>Positive cost weight for Bi-MDF deviation objective.</summary>
        public double Weight = 1.0;
        /// <summary>Exact quantized integer subdivision count assigned by BiMdfQuantizer.</summary>
        public int QuantizedCount;
        /// <summary>True if this arc lies on a sharp feature/crease curve.</summary>
        public bool IsFeature;
        /// <summary>Optional ordered vertex IDs along the working DMesh3 from V0 to V1 (inclusive).</summary>
        public int[] MeshVertices;
        /// <summary>Optional polyline sample positions from V0 to V1 (inclusive).</summary>
        public Vector3d[] Polyline;
        /// <summary>Exact rational normalized cumulative arc lengths at each polyline sample (optional).</summary>
        public double[] CumLengths;

        public int Other(int v) => v == V0 ? V1 : V0;

        /// <summary>
        /// Evaluates an exact seam subdivision point k / QuantizedCount along this arc,
        /// using ExactRat for the parameter and rounding to double only at emission.
        /// </summary>
        public Vector3d SampleExact(int k, int count, DMesh3 mesh)
        {
            if (count <= 0) throw new ArgumentOutOfRangeException(nameof(count));
            if (k <= 0) return Polyline != null && Polyline.Length > 0 ? Polyline[0] : mesh.GetVertex(MeshVertices[0]);
            if (k >= count) {
                if (Polyline != null && Polyline.Length > 0) return Polyline[Polyline.Length - 1];
                return mesh.GetVertex(MeshVertices[MeshVertices.Length - 1]);
            }
            ExactRat u = new ExactRat(k, count);
            if (Polyline != null && Polyline.Length >= 2) {
                EnsureCumLengths();
                double target = u.ToDouble() * CumLengths[CumLengths.Length - 1];
                int hi = 1;
                while (hi < CumLengths.Length - 1 && CumLengths[hi] < target) hi++;
                int lo = hi - 1;
                double seg = CumLengths[hi] - CumLengths[lo];
                double t = seg > 0 ? (target - CumLengths[lo]) / seg : 0;
                if (t < 0) t = 0; else if (t > 1) t = 1;
                return (1.0 - t) * Polyline[lo] + t * Polyline[hi];
            }
            if (MeshVertices != null && MeshVertices.Length >= 2) {
                int n = MeshVertices.Length - 1;
                // Exact rational index mapping k / count * n = (k*n) / count
                ExactRat scaled = u * new ExactRat(n, 1);
                BigInteger idxBi = scaled.Num / scaled.Den;
                int lo = (int)idxBi;
                if (lo >= n) return mesh.GetVertex(MeshVertices[n]);
                ExactRat frac = scaled - new ExactRat(idxBi, BigInteger.One);
                double t = frac.ToDouble();
                return (1.0 - t) * mesh.GetVertex(MeshVertices[lo]) + t * mesh.GetVertex(MeshVertices[lo + 1]);
            }
            throw new InvalidOperationException("TMeshArc has neither Polyline nor MeshVertices.");
        }

        void EnsureCumLengths()
        {
            if (CumLengths != null && CumLengths.Length == Polyline.Length) return;
            CumLengths = new double[Polyline.Length];
            double acc = 0;
            for (int i = 1; i < Polyline.Length; ++i) {
                acc += Polyline[i].Distance(Polyline[i - 1]);
                CumLengths[i] = acc;
            }
            if (acc <= 0) {
                for (int i = 1; i < Polyline.Length; ++i) CumLengths[i] = i;
            }
        }
    }

    /// <summary>
    /// Simple topological-disk polygonal patch in a T-mesh layout.
    /// HalfArcs list the cyclic CCW boundary half-arcs; LogicalSides optionally group consecutive
    /// half-arcs separated by corners (not T-junctions) for opposite-side quad balance constraints.
    /// </summary>
    internal sealed class TMeshPatch
    {
        public int Id;
        /// <summary>Ordered cyclic list of half-arc IDs (2*arcId or 2*arcId+1).</summary>
        public readonly List<int> HalfArcs = new List<int>();
        /// <summary>Optional logical sides (each is a list of indices into HalfArcs).</summary>
        public readonly List<List<int>> LogicalSides = new List<List<int>>();
        /// <summary>True if this patch has 4 logical sides eligible for opposite-side balance constraints.</summary>
        public bool IsQuadConstrained;
        /// <summary>Exact disjoint list of triangle IDs on the working DMesh3 covered by this patch.</summary>
        public int[] SourceTriangles;
        /// <summary>Connected-component ID of the input surface containing this patch.</summary>
        public int ComponentId;
        /// <summary>Optional surface area of the patch in working units squared (NaN = unknown); BiMdfQuantizer uses it to size sliver patches.</summary>
        public double Area = double.NaN;
    }

    /// <summary>
    /// Coarse polygonal T-mesh layout over a triangle mesh or abstract patch graph
    /// (clean-room design from QuadWild 2021 §5 and Bi-MDF 2023 §3; docs/design/TMESH_BIMDF_QUAD.md).
    /// All topological connectivity and integer quantization counts are exact.
    /// </summary>
    internal sealed class TMeshLayout
    {
        public readonly List<TMeshVertex> Vertices = new List<TMeshVertex>();
        public readonly List<TMeshArc> Arcs = new List<TMeshArc>();
        public readonly List<TMeshPatch> Patches = new List<TMeshPatch>();
        public bool IsClosed = true;

        public int AddVertex(Vector3d position, TMeshVertexKind kind = TMeshVertexKind.Interior, int sourceVertexId = -1)
        {
            int id = Vertices.Count;
            Vertices.Add(new TMeshVertex { Id = id, Position = position, Kind = kind, SourceVertexId = sourceVertexId });
            return id;
        }

        public int AddArc(int v0, int v1, double length, int minCount = 1, double weight = 1.0, bool isFeature = false, int maxCount = 0)
        {
            int id = Arcs.Count;
            Arcs.Add(new TMeshArc {
                Id = id,
                V0 = v0,
                V1 = v1,
                Length = length,
                MinCount = Math.Max(1, minCount),
                MaxCount = maxCount,
                Weight = weight,
                IsFeature = isFeature
            });
            return id;
        }

        public int AddPatch(IEnumerable<int> halfArcs, int componentId = 0)
        {
            int id = Patches.Count;
            var p = new TMeshPatch { Id = id, ComponentId = componentId };
            p.HalfArcs.AddRange(halfArcs);
            Patches.Add(p);
            return id;
        }

        public int HalfArcStart(int ha)
        {
            var a = Arcs[ha >> 1];
            return (ha & 1) == 0 ? a.V0 : a.V1;
        }

        public int HalfArcEnd(int ha)
        {
            var a = Arcs[ha >> 1];
            return (ha & 1) == 0 ? a.V1 : a.V0;
        }

        public static int Twin(int ha) => ha ^ 1;

        /// <summary>
        /// Validates topological invariants of the layout before quantization.
        /// Returns null when valid, otherwise a concise diagnostic message.
        /// </summary>
        public string ValidateTopology()
        {
            if (Patches.Count == 0) return "no patches";
            int nHa = Arcs.Count * 2;
            var haCount = new int[nHa];
            for (int e = 0; e < Arcs.Count; ++e) {
                var a = Arcs[e];
                if (a.V0 < 0 || a.V0 >= Vertices.Count || a.V1 < 0 || a.V1 >= Vertices.Count)
                    return "arc " + e + " vertex out of range";
                if (!(a.Length > 0) || double.IsNaN(a.Length) || double.IsInfinity(a.Length))
                    return "arc " + e + " has non-positive or non-finite length";
                if (a.MinCount < 1)
                    return "arc " + e + " MinCount < 1";
                if (a.MaxCount > 0 && a.MaxCount < a.MinCount)
                    return "arc " + e + " MaxCount < MinCount";
            }
            for (int pi = 0; pi < Patches.Count; ++pi) {
                var p = Patches[pi];
                if (p.HalfArcs.Count == 0) return "patch " + pi + " has no half-arcs";
                for (int i = 0; i < p.HalfArcs.Count; ++i) {
                    int ha = p.HalfArcs[i];
                    if (ha < 0 || ha >= nHa) return "patch " + pi + " half-arc out of range";
                    haCount[ha]++;
                    int haNext = p.HalfArcs[(i + 1) % p.HalfArcs.Count];
                    if (HalfArcEnd(ha) != HalfArcStart(haNext))
                        return "patch " + pi + " cycle broken at step " + i + " (" + HalfArcEnd(ha) + " != " + HalfArcStart(haNext) + ")";
                }
            }
            for (int ha = 0; ha < nHa; ++ha) {
                if (IsClosed && haCount[ha] != 1)
                    return "closed layout half-arc " + ha + " used " + haCount[ha] + " times";
                if (!IsClosed && haCount[ha] > 1)
                    return "open layout half-arc " + ha + " used " + haCount[ha] + " times";
            }
            return null;
        }

        /// <summary>
        /// Validates exact integer quantization invariants using BigInteger arithmetic:
        /// lower/upper bounds, even perimeter sum per patch, perimeter &gt;= 4, and no parallel-arc collapse to length 1.
        /// </summary>
        public string ValidateQuantization()
        {
            for (int e = 0; e < Arcs.Count; ++e) {
                var a = Arcs[e];
                if (a.QuantizedCount < a.MinCount)
                    return "arc " + e + " count " + a.QuantizedCount + " < MinCount " + a.MinCount;
                if (a.MaxCount > 0 && a.QuantizedCount > a.MaxCount)
                    return "arc " + e + " count " + a.QuantizedCount + " > MaxCount " + a.MaxCount;
            }
            // Check no two distinct arcs share the same unordered endpoints with count == 1 (duplicate quad edge)
            var edgePairs = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            long nv = Vertices.Count;
            for (int e = 0; e < Arcs.Count; ++e) {
                var a = Arcs[e];
                if (a.V0 == a.V1 && a.QuantizedCount < 3)
                    return "self-loop arc " + e + " count " + a.QuantizedCount + " < 3";
                if (a.QuantizedCount == 1) {
                    int lo = Math.Min(a.V0, a.V1), hi = Math.Max(a.V0, a.V1);
                    long key = lo * nv + hi;
                    if (edgePairs.TryGetValue(key, out int prev))
                        return "parallel arcs " + prev + " and " + e + " both quantized to 1 (duplicate edge)";
                    edgePairs[key] = e;
                }
            }
            for (int pi = 0; pi < Patches.Count; ++pi) {
                var p = Patches[pi];
                BigInteger sum = BigInteger.Zero;
                for (int i = 0; i < p.HalfArcs.Count; ++i)
                    sum += Arcs[p.HalfArcs[i] >> 1].QuantizedCount;
                if (sum < 4) return "patch " + pi + " perimeter " + sum + " < 4";
                if (!sum.IsEven) return "patch " + pi + " perimeter " + sum + " is odd";
            }
            return null;
        }

        /// <summary>Exact Euler characteristic V - E + P of the coarse layout.</summary>
        public int EulerCharacteristic => Vertices.Count - Arcs.Count + Patches.Count;

        /// <summary>Exact perimeter sum of patch p using BigInteger.</summary>
        public BigInteger PatchPerimeter(int patchId)
        {
            var p = Patches[patchId];
            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < p.HalfArcs.Count; ++i)
                sum += Arcs[p.HalfArcs[i] >> 1].QuantizedCount;
            return sum;
        }
    }
}
