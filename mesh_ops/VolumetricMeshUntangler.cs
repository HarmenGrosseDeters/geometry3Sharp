// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Implemented from:
//   V. Garanzha, I. Kaporin, L. Kudryavtseva, F. Protais, N. Ray, D. Sokolov,
//   "Foldover-free maps in 50 lines of code", ACM Transactions on Graphics 40(4), 2021.
using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary> Status reported by <see cref="VolumetricMeshUntangler.Compute"/>. </summary>
    public enum VolumetricUntangleStatus
    {
        /// <summary> Every output vertex is finite and every output element passes exact validity checks. </summary>
        Success,
        /// <summary> Input vertices, elements, rest positions, targets, or pin masks failed validation. </summary>
        InvalidInput,
        /// <summary> Solver options are out of range or non-finite. </summary>
        InvalidOptions,
        /// <summary> One or more elements remained inverted or invalid after the stage budget completed. </summary>
        InvertedElements,
        /// <summary> Optimization or coordinate restoration produced a non-finite vertex coordinate. </summary>
        NonFiniteResult,
        /// <summary> Stopped early because <see cref="VolumetricMeshUntangler.CancelF"/> returned true. </summary>
        Cancelled
    }

    /// <summary> Result returned by <see cref="VolumetricMeshUntangler.Compute"/>. </summary>
    public sealed class VolumetricUntangleResult
    {
        /// <summary> Terminal status of the untangling run. </summary>
        public VolumetricUntangleStatus Status;
        /// <summary> True iff <see cref="Status"/> is <see cref="VolumetricUntangleStatus.Success"/>. </summary>
        public bool Ok { get { return Status == VolumetricUntangleStatus.Success; } }
        /// <summary> Human-readable diagnostic when <see cref="Ok"/> is false, otherwise null. </summary>
        public string Error;
        /// <summary> New output tetrahedral mesh when constructed from a <see cref="TetMesh3"/>; null for raw element inputs. </summary>
        public TetMesh3 TetMesh;
        /// <summary> Output vertex array (same length as input vertices; pinned and unused vertices copy input doubles verbatim). </summary>
        public Vector3d[] Vertices;
        /// <summary> Number of invalid elements in the input mesh under exact orientation predicates. </summary>
        public int InitialInvalidElements;
        /// <summary> Number of invalid elements remaining in the restored output mesh under exact orientation predicates. </summary>
        public int FinalInvalidElements;
        /// <summary> Number of Phase 1 continuation stages executed. </summary>
        public int StagesUsed;
        /// <summary> Total Gauss-Newton sweeps executed across Phase 1 and Phase 2. </summary>
        public int SweepsUsed;
        /// <summary> Total regularized barrier energy at start (normalized working frame). </summary>
        public double InitialEnergy;
        /// <summary> Total barrier energy at exit (normalized working frame; eps = 0 when valid). </summary>
        public double FinalEnergy;
        /// <summary> Minimum Verdict Scaled Jacobian across output hexahedra (0 for tetrahedral meshes or empty). </summary>
        public double MinScaledJacobian;
        internal int[] VertexColors;
        internal int MaxColorClassSize;
    }

    /// <summary>
    /// 3D regularized barrier untangler for tetrahedral and hexahedral meshes, after Garanzha et al. (2021).
    /// Minimizes the regularized shape-and-volume barrier energy using deterministic greedy vertex coloring,
    /// parallel per-color 3x3 Gauss-Newton updates with a globally positive-semidefinite Hessian, exact power-of-two
    /// working normalization, and exact <see cref="ExactPredicates.Orient3d(Vector3d, Vector3d, Vector3d, Vector3d)"/>
    /// certification in restored world coordinates (plus Verdict's 9th principal-axes check for hexahedra).
    /// Input meshes and vertex arrays are never modified. Unused vertices are skipped during validation and copied verbatim into the output.
    /// When boundary vertices are pinned, folded or tightly constrained boundary geometry can prevent adjacent elements from untangling; moving boundary vertices requires upstream surface-constrained boundary sliding.
    /// </summary>
    public class VolumetricMeshUntangler
    {
        readonly TetMesh3 _sourceTetMesh;
        readonly IReadOnlyList<Vector3d> _inputVertices;
        readonly IReadOnlyList<Index4i> _inputTets;
        readonly IReadOnlyList<int[]> _inputHexes;
        readonly bool _isHex;

        /// <summary> Optional rest-pose vertex coordinates defining reference element shapes for deformation untangling. </summary>
        public IReadOnlyList<Vector3d> RestVertices;
        /// <summary> Optional per-vertex pin mask. When null, boundary vertices are pinned automatically. </summary>
        public IReadOnlyList<bool> PinnedVertices;
        /// <summary> Optional soft target positions per vertex (length must match input vertex count). </summary>
        public IReadOnlyList<Vector3d> TargetPositions;
        /// <summary> Non-negative weight of the soft target pull term (0 disables target attraction). </summary>
        public double TargetWeight = 0.0;
        /// <summary> Blend factor theta in (0, 1] between shape term (theta) and volume term (1 - theta). </summary>
        public double ShapeWeight = 0.85;
        /// <summary> Hard upper bound on total Phase 1 sweeps (<c>(long)MaxStages * SweepsPerStage</c>) and on <see cref="SweepsPerStage"/>. </summary>
        public const int MaxTotalPhase1Sweeps = 4096;
        /// <summary> Hard upper bound on <see cref="PolishSweeps"/>. </summary>
        public const int MaxPolishSweeps = 256;

        /// <summary> Maximum number of Phase 1 continuation stages (product <c>(long)MaxStages * SweepsPerStage</c> must be &lt;= <see cref="MaxTotalPhase1Sweeps"/>). </summary>
        public int MaxStages = 16;
        /// <summary> Number of Gauss-Newton sweeps per Phase 1 continuation stage (in <c>[1, MaxTotalPhase1Sweeps]</c>). </summary>
        public int SweepsPerStage = 6;
        /// <summary> Number of exact-guarded Phase 2 polish sweeps once all elements are valid (in <c>[0, MaxPolishSweeps]</c>). </summary>
        public int PolishSweeps = 4;
        /// <summary> Initial regularization parameter epsilon; 0 selects an automatic value from the worst Jacobian determinant. </summary>
        public double InitialEpsilon = 0.0;
        /// <summary> Positive lower bound on the regularization parameter epsilon. </summary>
        public double MinimumEpsilon = 1e-12;
        /// <summary> Runs independent color classes via <see cref="gParallel.ForRange(int, Action{int})"/> when true (bit-identical to serial). </summary>
        public bool EnableParallel = true;
        /// <summary> Optional cancellation callback polled between stages and sweeps. </summary>
        public Func<bool> CancelF;

        /// <summary> Most recent result produced by <see cref="Compute"/>. </summary>
        public VolumetricUntangleResult Result { get; private set; }

        /// <summary> Creates an untangler for a <see cref="TetMesh3"/>. Input mesh is not modified. </summary>
        public VolumetricMeshUntangler(TetMesh3 mesh)
        {
            _sourceTetMesh = mesh;
            _inputVertices = mesh != null ? mesh.Vertices : null;
            _inputTets = mesh != null ? mesh.Tets : null;
            _isHex = false;
        }

        /// <summary> Creates an untangler for a raw tetrahedral mesh. Inputs are not modified. </summary>
        public VolumetricMeshUntangler(IReadOnlyList<Vector3d> vertices, IReadOnlyList<Index4i> tets)
        {
            _inputVertices = vertices;
            _inputTets = tets;
            _isHex = false;
        }

        /// <summary> Creates an untangler for a hexahedral mesh in standard VTK vertex order. Inputs are not modified. </summary>
        public VolumetricMeshUntangler(IReadOnlyList<Vector3d> vertices, IReadOnlyList<int[]> hexes)
        {
            _inputVertices = vertices;
            _inputHexes = hexes;
            _isHex = true;
        }

        struct TetRecord
        {
            public int V0, V1, V2, V3;
            public int ElemId;
            public double M00, M01, M02;
            public double M10, M11, M12;
            public double M20, M21, M22;
        }

        struct TetRef
        {
            public int TetIdx;
            public int Role; // 0=V0, 1=V1, 2=V2, 3=V3
        }

        struct DirectedTriKey : IEquatable<DirectedTriKey>
        {
            public readonly int A, B, C;
            public DirectedTriKey(int a, int b, int c)
            {
                if (b < a && b <= c) { A = b; B = c; C = a; }
                else if (c < a && c <= b) { A = c; B = a; C = b; }
                else { A = a; B = b; C = c; }
            }
            public DirectedTriKey Reversed() => new DirectedTriKey(A, C, B);
            public bool Equals(DirectedTriKey other) => A == other.A && B == other.B && C == other.C;
            public override bool Equals(object obj) => obj is DirectedTriKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked { return (((A * 73856093) ^ B) * 397) ^ C; }
            }
        }

        struct DirectedQuadKey : IEquatable<DirectedQuadKey>
        {
            public readonly int A, B, C, D;
            public DirectedQuadKey(int a, int b, int c, int d)
            {
                if (b < a && b <= c && b <= d) { A = b; B = c; C = d; D = a; }
                else if (c < a && c <= b && c <= d) { A = c; B = d; C = a; D = b; }
                else if (d < a && d <= b && d <= c) { A = d; B = a; C = b; D = c; }
                else { A = a; B = b; C = c; D = d; }
            }
            public DirectedQuadKey Reversed() => new DirectedQuadKey(A, D, C, B);
            public bool Equals(DirectedQuadKey other) =>
                A == other.A && B == other.B && C == other.C && D == other.D;
            public override bool Equals(object obj) => obj is DirectedQuadKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked {
                    int h = A * 73856093;
                    h = (h * 397) ^ B;
                    h = (h * 397) ^ C;
                    h = (h * 397) ^ D;
                    return h;
                }
            }
        }

        struct EdgeKey : IEquatable<EdgeKey>
        {
            public readonly int A, B;
            public EdgeKey(int a, int b)
            {
                if (a < b) { A = a; B = b; }
                else { A = b; B = a; }
            }
            public bool Equals(EdgeKey other) => A == other.A && B == other.B;
            public override bool Equals(object obj) => obj is EdgeKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked { return (A * 397) ^ B; }
            }
        }

        static readonly int[][] TetLocalFaces = {
            new[] { 1, 2, 3 },
            new[] { 0, 3, 2 },
            new[] { 0, 1, 3 },
            new[] { 0, 2, 1 }
        };

        static readonly int[][] TetLocalEdges = {
            new[] { 0, 1 }, new[] { 0, 2 }, new[] { 0, 3 },
            new[] { 1, 2 }, new[] { 1, 3 }, new[] { 2, 3 }
        };

        static bool IsFinite(double v) => Math.Abs(v) <= double.MaxValue;
        static bool IsFinite(in Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        static Vector3d ScaleVec(in Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        /// <summary> Exact IEEE 754 ceiling binary exponent so 2^exp &gt;= extent &gt; 2^(exp-1). </summary>
        static int PowerScaleExp(double extent)
        {
            long bits = BitConverter.DoubleToInt64Bits(extent);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long mant = bits & ((1L << 52) - 1L);
            if (rawExp == 0) {
                if (mant == 0L) return 0;
                int e = -1022;
                while ((mant & (1L << 52)) == 0) {
                    mant <<= 1;
                    e--;
                }
                return mant == (1L << 52) ? e : e + 1;
            }
            int exp = rawExp - 1023;
            return mant == 0 ? exp : exp + 1;
        }

        /// <summary> Cross-platform bit-identical cube root for finite strictly positive values. </summary>
        static double DeterministicCbrtPositive(double x)
        {
            double y = CoreMath.Exp(CoreMath.Log(x) * (1.0 / 3.0));
            for (int i = 0; i < 2; i++) {
                double y3 = y * y * y;
                double num = y3 + 2.0 * x;
                double den = 2.0 * y3 + x;
                if (den > 0.0 && IsFinite(num) && IsFinite(den))
                    y *= num / den;
            }
            return y;
        }

        static bool Invert3x3(
            in Vector3d c0, in Vector3d c1, in Vector3d c2,
            out double m00, out double m01, out double m02,
            out double m10, out double m11, out double m12,
            out double m20, out double m21, out double m22)
        {
            Vector3d r0 = c1.Cross(c2);
            Vector3d r1 = c2.Cross(c0);
            Vector3d r2 = c0.Cross(c1);
            double det = c0.Dot(r0);
            if (!IsFinite(det) || det <= 0.0) {
                m00 = m01 = m02 = m10 = m11 = m12 = m20 = m21 = m22 = 0.0;
                return false;
            }
            double invDet = 1.0 / det;
            m00 = r0.x * invDet; m01 = r0.y * invDet; m02 = r0.z * invDet;
            m10 = r1.x * invDet; m11 = r1.y * invDet; m12 = r1.z * invDet;
            m20 = r2.x * invDet; m21 = r2.y * invDet; m22 = r2.z * invDet;
            return IsFinite(m00) && IsFinite(m01) && IsFinite(m02) &&
                   IsFinite(m10) && IsFinite(m11) && IsFinite(m12) &&
                   IsFinite(m20) && IsFinite(m21) && IsFinite(m22);
        }

        static bool SolveSym3x3(
            double a00, double a01, double a02, double a11, double a12, double a22,
            double b0, double b1, double b2, out Vector3d x)
        {
            double c00 = a11 * a22 - a12 * a12;
            double c01 = a02 * a12 - a01 * a22;
            double c02 = a01 * a12 - a02 * a11;
            double det = a00 * c00 + a01 * c01 + a02 * c02;
            if (!IsFinite(det) || Math.Abs(det) <= 1e-24) {
                x = Vector3d.Zero;
                return false;
            }
            double invDet = 1.0 / det;
            double c11 = a00 * a22 - a02 * a02;
            double c12 = a01 * a02 - a00 * a12;
            double c22 = a00 * a11 - a01 * a01;
            x = new Vector3d(
                (c00 * b0 + c01 * b1 + c02 * b2) * invDet,
                (c01 * b0 + c11 * b1 + c12 * b2) * invDet,
                (c02 * b0 + c12 * b1 + c22 * b2) * invDet);
            return IsFinite(x);
        }

        VolumetricUntangleResult Fail(VolumetricUntangleStatus status, string error)
        {
            var r = new VolumetricUntangleResult { Status = status, Error = error };
            Result = r;
            return r;
        }

        /// <summary> Runs the 3D regularized barrier untangler on a fresh copy of the input vertices. </summary>
        public VolumetricUntangleResult Compute()
        {
            Result = null;

            // Validate options
            if (!IsFinite(TargetWeight) || TargetWeight < 0.0)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "TargetWeight must be finite and >= 0");
            if (!IsFinite(ShapeWeight) || ShapeWeight <= 0.0 || ShapeWeight > 1.0)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "ShapeWeight must be finite and in (0, 1]");
            if (MaxStages < 0)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "MaxStages must be >= 0");
            if (SweepsPerStage < 1 || SweepsPerStage > MaxTotalPhase1Sweeps)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "SweepsPerStage must be in [1, " + MaxTotalPhase1Sweeps + "]");
            if ((long)MaxStages * SweepsPerStage > MaxTotalPhase1Sweeps)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "MaxStages * SweepsPerStage must be <= " + MaxTotalPhase1Sweeps);
            if (PolishSweeps < 0 || PolishSweeps > MaxPolishSweeps)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "PolishSweeps must be in [0, " + MaxPolishSweeps + "]");
            if (!IsFinite(InitialEpsilon) || InitialEpsilon < 0.0)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "InitialEpsilon must be finite and >= 0");
            if (!IsFinite(MinimumEpsilon) || MinimumEpsilon <= 0.0)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "MinimumEpsilon must be finite and > 0");
            if (InitialEpsilon > 0.0 && MinimumEpsilon > InitialEpsilon)
                return Fail(VolumetricUntangleStatus.InvalidOptions, "MinimumEpsilon must be <= InitialEpsilon");

            // Validate inputs
            if (_inputVertices == null || _inputVertices.Count == 0)
                return Fail(VolumetricUntangleStatus.InvalidInput, "no vertices");
            int elemCount = _isHex ? (_inputHexes != null ? _inputHexes.Count : 0) : (_inputTets != null ? _inputTets.Count : 0);
            if (elemCount == 0)
                return Fail(VolumetricUntangleStatus.InvalidInput, _isHex ? "no hexes" : "no tets");
            if (_isHex && elemCount > int.MaxValue / 32)
                return Fail(VolumetricUntangleStatus.InvalidInput, "too many hexes");
            if (!_isHex && elemCount > int.MaxValue / 4)
                return Fail(VolumetricUntangleStatus.InvalidInput, "too many tets");

            int nv = _inputVertices.Count;
            if (RestVertices != null && RestVertices.Count != nv)
                return Fail(VolumetricUntangleStatus.InvalidInput, "RestVertices count must match vertex count");
            if (PinnedVertices != null && PinnedVertices.Count != nv)
                return Fail(VolumetricUntangleStatus.InvalidInput, "PinnedVertices count must match vertex count");
            if (TargetPositions != null && TargetPositions.Count != nv)
                return Fail(VolumetricUntangleStatus.InvalidInput, "TargetPositions count must match vertex count");

            var used = new bool[nv];
            if (_isHex) {
                for (int hid = 0; hid < elemCount; hid++) {
                    int[] h = _inputHexes[hid];
                    if (h == null || h.Length != 8)
                        return Fail(VolumetricUntangleStatus.InvalidInput, "hex " + hid + " does not have 8 vertices");
                    for (int i = 0; i < 8; i++) {
                        int v = h[i];
                        if (v < 0 || v >= nv)
                            return Fail(VolumetricUntangleStatus.InvalidInput, "hex " + hid + " has vertex index out of range");
                        for (int j = i + 1; j < 8; j++) {
                            if (v == h[j])
                                return Fail(VolumetricUntangleStatus.InvalidInput, "hex " + hid + " repeats vertex " + v);
                        }
                        used[v] = true;
                    }
                }
            } else {
                for (int tid = 0; tid < elemCount; tid++) {
                    Index4i t = _inputTets[tid];
                    if (t.a < 0 || t.a >= nv || t.b < 0 || t.b >= nv ||
                        t.c < 0 || t.c >= nv || t.d < 0 || t.d >= nv)
                        return Fail(VolumetricUntangleStatus.InvalidInput, "tet " + tid + " has vertex index out of range");
                    if (t.a == t.b || t.a == t.c || t.a == t.d ||
                        t.b == t.c || t.b == t.d || t.c == t.d)
                        return Fail(VolumetricUntangleStatus.InvalidInput, "tet " + tid + " repeats a vertex");
                    used[t.a] = used[t.b] = used[t.c] = used[t.d] = true;
                }
            }

            int firstUsed = -1;
            for (int i = 0; i < nv; i++) {
                if (!used[i]) continue;
                if (firstUsed < 0) firstUsed = i;
                if (!IsFinite(_inputVertices[i]))
                    return Fail(VolumetricUntangleStatus.InvalidInput, "non-finite input vertex " + i);
                if (RestVertices != null && !IsFinite(RestVertices[i]))
                    return Fail(VolumetricUntangleStatus.InvalidInput, "non-finite rest vertex " + i);
            }
            if (firstUsed < 0)
                return Fail(VolumetricUntangleStatus.InvalidInput, "no used vertices");

            // Exact shift-and-power-of-two scale frame over used vertices only
            Vector3d origin = _inputVertices[firstUsed];
            double extent = 0.0;
            for (int i = 0; i < nv; i++) {
                if (!used[i]) continue;
                Vector3d d = _inputVertices[i] - origin;
                if (!IsFinite(d))
                    return Fail(VolumetricUntangleStatus.InvalidInput, "vertex range is not representable");
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > extent) extent = m;
            }
            if (!(extent > 0.0) || !IsFinite(extent))
                return Fail(VolumetricUntangleStatus.InvalidInput, "degenerate zero-extent mesh");
            int scaleExp = PowerScaleExp(extent);

            var x = new Vector3d[nv];
            for (int i = 0; i < nv; i++) {
                if (used[i]) x[i] = ScaleVec(_inputVertices[i] - origin, -scaleExp);
            }

            Vector3d restOrigin = RestVertices != null ? RestVertices[firstUsed] : Vector3d.Zero;
            Vector3d[] restX = null;
            if (RestVertices != null) {
                restX = new Vector3d[nv];
                for (int i = 0; i < nv; i++) {
                    if (!used[i]) continue;
                    Vector3d d = RestVertices[i] - restOrigin;
                    if (!IsFinite(d))
                        return Fail(VolumetricUntangleStatus.InvalidInput, "rest vertex range is not representable");
                    restX[i] = ScaleVec(d, -scaleExp);
                    if (!IsFinite(restX[i]))
                        return Fail(VolumetricUntangleStatus.InvalidInput, "scaled rest vertex is not finite");
                }
            }

            // Build pin mask
            var pinned = new bool[nv];
            if (PinnedVertices != null) {
                for (int i = 0; i < nv; i++) pinned[i] = PinnedVertices[i];
            } else if (!_isHex && _sourceTetMesh != null && _sourceTetMesh.BoundaryTriangles != null && _sourceTetMesh.BoundaryTriangles.Count > 0) {
                var btris = _sourceTetMesh.BoundaryTriangles;
                for (int i = 0; i < btris.Count; i++) {
                    Index3i f = btris[i];
                    if (f.a >= 0 && f.a < nv) pinned[f.a] = true;
                    if (f.b >= 0 && f.b < nv) pinned[f.b] = true;
                    if (f.c >= 0 && f.c < nv) pinned[f.c] = true;
                }
            } else if (!_isHex) {
                var faces = new Dictionary<DirectedTriKey, int>(elemCount * 4);
                for (int tid = 0; tid < elemCount; tid++) {
                    Index4i t = _inputTets[tid];
                    for (int f = 0; f < 4; f++) {
                        int[] lf = TetLocalFaces[f];
                        var dk = new DirectedTriKey(t[lf[0]], t[lf[1]], t[lf[2]]);
                        faces[dk] = 1;
                    }
                }
                foreach (var kv in faces) {
                    if (!faces.ContainsKey(kv.Key.Reversed()))
                        pinned[kv.Key.A] = pinned[kv.Key.B] = pinned[kv.Key.C] = true;
                }
            } else {
                var faces = new Dictionary<DirectedQuadKey, int>(elemCount * 6);
                for (int hid = 0; hid < elemCount; hid++) {
                    int[] h = _inputHexes[hid];
                    for (int f = 0; f < 6; f++) {
                        int[] lf = HexMeshQuality.LocalFaces[f];
                        var dk = new DirectedQuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                        faces[dk] = 1;
                    }
                }
                foreach (var kv in faces) {
                    if (!faces.ContainsKey(kv.Key.Reversed()))
                        pinned[kv.Key.A] = pinned[kv.Key.B] = pinned[kv.Key.C] = pinned[kv.Key.D] = true;
                }
            }

            // Validate target positions for free used vertices
            Vector3d[] targetX = null;
            if (TargetPositions != null && TargetWeight > 0.0) {
                targetX = new Vector3d[nv];
                for (int i = 0; i < nv; i++) {
                    if (!used[i] || pinned[i]) continue;
                    if (!IsFinite(TargetPositions[i]))
                        return Fail(VolumetricUntangleStatus.InvalidInput, "non-finite target position at vertex " + i);
                    Vector3d d = TargetPositions[i] - origin;
                    if (!IsFinite(d))
                        return Fail(VolumetricUntangleStatus.InvalidInput, "target position range is not representable at vertex " + i);
                    targetX[i] = ScaleVec(d, -scaleExp);
                    if (!IsFinite(targetX[i]))
                        return Fail(VolumetricUntangleStatus.InvalidInput, "scaled target position is not finite at vertex " + i);
                }
            }

            // Compute characteristic edge length (normalized) and per-vertex local edge length
            var localEdge = new double[nv];
            for (int i = 0; i < nv; i++) localEdge[i] = double.MaxValue;
            double edgeLenSum = 0.0;
            long edgeLenCount = 0;
            double[] hexRestLen = null;

            if (_isHex) {
                hexRestLen = new double[elemCount];
                for (int hid = 0; hid < elemCount; hid++) {
                    int[] h = _inputHexes[hid];
                    double hSum = 0.0;
                    for (int e = 0; e < 12; e++) {
                        int[] le = HexMeshQuality.LocalEdges[e];
                        int a = h[le[0]], b = h[le[1]];
                        double len = (x[b] - x[a]).Length;
                        hSum += len;
                        edgeLenSum += len;
                        edgeLenCount++;
                        if (len > 0.0) {
                            if (len < localEdge[a]) localEdge[a] = len;
                            if (len < localEdge[b]) localEdge[b] = len;
                        }
                    }
                    hexRestLen[hid] = hSum / 12.0;
                }
            } else {
                var seenEdges = new HashSet<EdgeKey>();
                for (int tid = 0; tid < elemCount; tid++) {
                    Index4i t = _inputTets[tid];
                    for (int e = 0; e < 6; e++) {
                        int[] le = TetLocalEdges[e];
                        int a = t[le[0]], b = t[le[1]];
                        double len = (x[b] - x[a]).Length;
                        if (seenEdges.Add(new EdgeKey(a, b))) {
                            edgeLenSum += len;
                            edgeLenCount++;
                        }
                        if (len > 0.0) {
                            if (len < localEdge[a]) localEdge[a] = len;
                            if (len < localEdge[b]) localEdge[b] = len;
                        }
                    }
                }
            }

            double charLen = edgeLenCount > 0 ? edgeLenSum / edgeLenCount : 0.1;
            if (!(charLen > 0.0) || !IsFinite(charLen)) charLen = 0.1;
            for (int i = 0; i < nv; i++) {
                if (localEdge[i] == double.MaxValue || !(localEdge[i] > 0.0))
                    localEdge[i] = charLen;
            }
            if (_isHex) {
                double minHexLen = 1e-6 * charLen;
                for (int hid = 0; hid < elemCount; hid++) {
                    if (!(hexRestLen[hid] > minHexLen)) hexRestLen[hid] = charLen;
                }
            }

            // Build unified TetRecord array with reference inverses M = W^-1
            if (_isHex && elemCount > int.MaxValue / 8)
                return Fail(VolumetricUntangleStatus.InvalidInput, "too many hexes");
            int numTets = _isHex ? elemCount * 8 : elemCount;
            var tets = new TetRecord[numTets];
            if (_isHex) {
                for (int hid = 0; hid < elemCount; hid++) {
                    int[] h = _inputHexes[hid];
                    if (restX != null) {
                        double restSj;
                        if (!HexMeshQuality.IsHexValid(
                            RestVertices[h[0]], RestVertices[h[1]], RestVertices[h[2]], RestVertices[h[3]],
                            RestVertices[h[4]], RestVertices[h[5]], RestVertices[h[6]], RestVertices[h[7]], out restSj))
                            return Fail(VolumetricUntangleStatus.InvalidInput, "rest hex " + hid + " is invalid");
                    }
                    double invS = 1.0 / hexRestLen[hid];
                    for (int c = 0; c < 8; c++) {
                        int[] ct = HexMeshQuality.CornerTets[c];
                        int v0 = h[ct[3]], v1 = h[ct[0]], v2 = h[ct[1]], v3 = h[ct[2]];
                        int idx = hid * 8 + c;
                        if (restX != null) {
                            if (ExactPredicates.Orient3d(RestVertices[v0], RestVertices[v1], RestVertices[v2], RestVertices[v3]) <= 0)
                                return Fail(VolumetricUntangleStatus.InvalidInput, "rest hex " + hid + " corner " + c + " is not positively oriented");
                            Vector3d c0 = restX[v1] - restX[v0];
                            Vector3d c1 = restX[v2] - restX[v0];
                            Vector3d c2 = restX[v3] - restX[v0];
                            double m00, m01, m02, m10, m11, m12, m20, m21, m22;
                            if (!Invert3x3(c0, c1, c2, out m00, out m01, out m02, out m10, out m11, out m12, out m20, out m21, out m22))
                                return Fail(VolumetricUntangleStatus.InvalidInput, "rest hex " + hid + " corner " + c + " is singular");
                            tets[idx] = new TetRecord {
                                V0 = v0, V1 = v1, V2 = v2, V3 = v3, ElemId = hid,
                                M00 = m00, M01 = m01, M02 = m02,
                                M10 = m10, M11 = m11, M12 = m12,
                                M20 = m20, M21 = m21, M22 = m22
                            };
                        } else {
                            tets[idx] = new TetRecord {
                                V0 = v0, V1 = v1, V2 = v2, V3 = v3, ElemId = hid,
                                M00 = invS, M11 = invS, M22 = invS
                            };
                        }
                    }
                }
            } else {
                double invS = 1.0 / charLen;
                double invSqrt3 = 1.0 / Math.Sqrt(3.0);
                double invSqrt6 = 1.0 / Math.Sqrt(6.0);
                double sqrt32 = Math.Sqrt(1.5);
                double eq00 = invS, eq01 = -invSqrt3 * invS, eq02 = -invSqrt6 * invS;
                double eq11 = 2.0 * invSqrt3 * invS, eq12 = -invSqrt6 * invS;
                double eq22 = sqrt32 * invS;

                for (int tid = 0; tid < elemCount; tid++) {
                    Index4i t = _inputTets[tid];
                    if (restX != null) {
                        if (ExactPredicates.Orient3d(RestVertices[t.a], RestVertices[t.b], RestVertices[t.c], RestVertices[t.d]) <= 0)
                            return Fail(VolumetricUntangleStatus.InvalidInput, "rest tet " + tid + " is not positively oriented");
                        Vector3d c0 = restX[t.b] - restX[t.a];
                        Vector3d c1 = restX[t.c] - restX[t.a];
                        Vector3d c2 = restX[t.d] - restX[t.a];
                        double m00, m01, m02, m10, m11, m12, m20, m21, m22;
                        if (!Invert3x3(c0, c1, c2, out m00, out m01, out m02, out m10, out m11, out m12, out m20, out m21, out m22))
                            return Fail(VolumetricUntangleStatus.InvalidInput, "rest tet " + tid + " is singular");
                        tets[tid] = new TetRecord {
                            V0 = t.a, V1 = t.b, V2 = t.c, V3 = t.d, ElemId = tid,
                            M00 = m00, M01 = m01, M02 = m02,
                            M10 = m10, M11 = m11, M12 = m12,
                            M20 = m20, M21 = m21, M22 = m22
                        };
                    } else {
                        tets[tid] = new TetRecord {
                            V0 = t.a, V1 = t.b, V2 = t.c, V3 = t.d, ElemId = tid,
                            M00 = eq00, M01 = eq01, M02 = eq02,
                            M11 = eq11, M12 = eq12,
                            M22 = eq22
                        };
                    }
                }
            }

            // Build flat CSR vertex -> tet and vertex -> element incidence arrays
            var vtxTetCounts = new int[nv];
            for (int ti = 0; ti < numTets; ti++) {
                TetRecord tr = tets[ti];
                vtxTetCounts[tr.V0]++;
                vtxTetCounts[tr.V1]++;
                vtxTetCounts[tr.V2]++;
                vtxTetCounts[tr.V3]++;
            }
            var vtxTetStart = new int[nv + 1];
            for (int i = 0; i < nv; i++) vtxTetStart[i + 1] = vtxTetStart[i] + vtxTetCounts[i];
            var flatTets = new TetRef[vtxTetStart[nv]];
            var tetCursor = (int[])vtxTetStart.Clone();
            for (int ti = 0; ti < numTets; ti++) {
                TetRecord tr = tets[ti];
                flatTets[tetCursor[tr.V0]++] = new TetRef { TetIdx = ti, Role = 0 };
                flatTets[tetCursor[tr.V1]++] = new TetRef { TetIdx = ti, Role = 1 };
                flatTets[tetCursor[tr.V2]++] = new TetRef { TetIdx = ti, Role = 2 };
                flatTets[tetCursor[tr.V3]++] = new TetRef { TetIdx = ti, Role = 3 };
            }

            var vtxElemCounts = new int[nv];
            for (int eid = 0; eid < elemCount; eid++) {
                if (_isHex) {
                    int[] h = _inputHexes[eid];
                    for (int k = 0; k < 8; k++) vtxElemCounts[h[k]]++;
                } else {
                    Index4i t = _inputTets[eid];
                    vtxElemCounts[t.a]++; vtxElemCounts[t.b]++; vtxElemCounts[t.c]++; vtxElemCounts[t.d]++;
                }
            }
            var vtxElemStart = new int[nv + 1];
            for (int i = 0; i < nv; i++) vtxElemStart[i + 1] = vtxElemStart[i] + vtxElemCounts[i];
            var flatElems = new int[vtxElemStart[nv]];
            var elemCursor = (int[])vtxElemStart.Clone();
            for (int eid = 0; eid < elemCount; eid++) {
                if (_isHex) {
                    int[] h = _inputHexes[eid];
                    for (int k = 0; k < 8; k++) flatElems[elemCursor[h[k]]++] = eid;
                } else {
                    Index4i t = _inputTets[eid];
                    flatElems[elemCursor[t.a]++] = eid;
                    flatElems[elemCursor[t.b]++] = eid;
                    flatElems[elemCursor[t.c]++] = eid;
                    flatElems[elemCursor[t.d]++] = eid;
                }
            }

            // Deterministic greedy vertex coloring (free used vertices sharing an element get distinct colors)
            var colorOf = new int[nv];
            for (int i = 0; i < nv; i++) colorOf[i] = -1;
            var usedColors = new HashSet<int>();
            int maxColor = -1;
            for (int vid = 0; vid < nv; vid++) {
                if (!used[vid] || pinned[vid] || vtxTetCounts[vid] == 0) continue;
                usedColors.Clear();
                for (int ei = vtxElemStart[vid]; ei < vtxElemStart[vid + 1]; ei++) {
                    int eid = flatElems[ei];
                    if (_isHex) {
                        int[] h = _inputHexes[eid];
                        for (int k = 0; k < 8; k++) {
                            int c = colorOf[h[k]];
                            if (c >= 0) usedColors.Add(c);
                        }
                    } else {
                        Index4i t = _inputTets[eid];
                        int c;
                        if ((c = colorOf[t.a]) >= 0) usedColors.Add(c);
                        if ((c = colorOf[t.b]) >= 0) usedColors.Add(c);
                        if ((c = colorOf[t.c]) >= 0) usedColors.Add(c);
                        if ((c = colorOf[t.d]) >= 0) usedColors.Add(c);
                    }
                }
                int chosen = 0;
                while (usedColors.Contains(chosen)) chosen++;
                colorOf[vid] = chosen;
                if (chosen > maxColor) maxColor = chosen;
            }
            int numColors = maxColor + 1;
            var colorLists = new List<int>[numColors];
            for (int c = 0; c < numColors; c++) colorLists[c] = new List<int>();
            for (int vid = 0; vid < nv; vid++) {
                if (colorOf[vid] >= 0) colorLists[colorOf[vid]].Add(vid);
            }

            Vector3d ToWorld(int i, in Vector3d xi)
            {
                return (!used[i] || pinned[i]) ? _inputVertices[i] : origin + ScaleVec(xi, scaleExp);
            }

            // Helper: exact element validity in restored world coordinates (prevents working-vs-world exit drift)
            bool AllIncidentElemsValid(int vid, in Vector3d cand)
            {
                Vector3d candW = ToWorld(vid, cand);
                if (!IsFinite(candW)) return false;

                if (_isHex) {
                    for (int ei = vtxElemStart[vid]; ei < vtxElemStart[vid + 1]; ei++) {
                        int[] h = _inputHexes[flatElems[ei]];
                        Vector3d p0 = h[0] == vid ? candW : ToWorld(h[0], x[h[0]]);
                        Vector3d p1 = h[1] == vid ? candW : ToWorld(h[1], x[h[1]]);
                        Vector3d p2 = h[2] == vid ? candW : ToWorld(h[2], x[h[2]]);
                        Vector3d p3 = h[3] == vid ? candW : ToWorld(h[3], x[h[3]]);
                        Vector3d p4 = h[4] == vid ? candW : ToWorld(h[4], x[h[4]]);
                        Vector3d p5 = h[5] == vid ? candW : ToWorld(h[5], x[h[5]]);
                        Vector3d p6 = h[6] == vid ? candW : ToWorld(h[6], x[h[6]]);
                        Vector3d p7 = h[7] == vid ? candW : ToWorld(h[7], x[h[7]]);
                        double sj;
                        if (!HexMeshQuality.IsHexValid(p0, p1, p2, p3, p4, p5, p6, p7, out sj))
                            return false;
                    }
                    return true;
                } else {
                    for (int ei = vtxElemStart[vid]; ei < vtxElemStart[vid + 1]; ei++) {
                        Index4i t = _inputTets[flatElems[ei]];
                        Vector3d p0 = t.a == vid ? candW : ToWorld(t.a, x[t.a]);
                        Vector3d p1 = t.b == vid ? candW : ToWorld(t.b, x[t.b]);
                        Vector3d p2 = t.c == vid ? candW : ToWorld(t.c, x[t.c]);
                        Vector3d p3 = t.d == vid ? candW : ToWorld(t.d, x[t.d]);
                        if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2) || !IsFinite(p3) ||
                            ExactPredicates.Orient3d(p0, p1, p2, p3) <= 0)
                            return false;
                    }
                    return true;
                }
            }

            // Checks element validity in restored world coordinates (via ToWorld) while reporting minDet in working space.
            int CountInvalidWorking(out double minDet, bool[] invalidElemMask = null)
            {
                if (invalidElemMask != null) Array.Clear(invalidElemMask, 0, invalidElemMask.Length);
                minDet = double.MaxValue;
                int bad = 0;
                for (int ti = 0; ti < numTets; ti++) {
                    TetRecord tr = tets[ti];
                    Vector3d e0 = x[tr.V1] - x[tr.V0];
                    Vector3d e1 = x[tr.V2] - x[tr.V0];
                    Vector3d e2 = x[tr.V3] - x[tr.V0];
                    Vector3d j0 = e0 * tr.M00 + e1 * tr.M10 + e2 * tr.M20;
                    Vector3d j1 = e0 * tr.M01 + e1 * tr.M11 + e2 * tr.M21;
                    Vector3d j2 = e0 * tr.M02 + e1 * tr.M12 + e2 * tr.M22;
                    double det = j0.Dot(j1.Cross(j2));
                    if (det < minDet) minDet = det;
                }

                if (_isHex) {
                    for (int hid = 0; hid < elemCount; hid++) {
                        int[] h = _inputHexes[hid];
                        double sj;
                        if (!HexMeshQuality.IsHexValid(
                            ToWorld(h[0], x[h[0]]), ToWorld(h[1], x[h[1]]), ToWorld(h[2], x[h[2]]), ToWorld(h[3], x[h[3]]),
                            ToWorld(h[4], x[h[4]]), ToWorld(h[5], x[h[5]]), ToWorld(h[6], x[h[6]]), ToWorld(h[7], x[h[7]]),
                            out sj)) {
                            bad++;
                            if (invalidElemMask != null) invalidElemMask[hid] = true;
                        }
                    }
                } else {
                    for (int tid = 0; tid < elemCount; tid++) {
                        Index4i t = _inputTets[tid];
                        Vector3d p0 = ToWorld(t.a, x[t.a]);
                        Vector3d p1 = ToWorld(t.b, x[t.b]);
                        Vector3d p2 = ToWorld(t.c, x[t.c]);
                        Vector3d p3 = ToWorld(t.d, x[t.d]);
                        if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2) || !IsFinite(p3) ||
                            ExactPredicates.Orient3d(p0, p1, p2, p3) <= 0) {
                            bad++;
                            if (invalidElemMask != null) invalidElemMask[tid] = true;
                        }
                    }
                }
                return bad;
            }

            int CountInvalidWorld(Vector3d[] verts)
            {
                int bad = 0;
                if (_isHex) {
                    for (int hid = 0; hid < elemCount; hid++) {
                        int[] h = _inputHexes[hid];
                        double sj;
                        if (!HexMeshQuality.IsHexValid(verts[h[0]], verts[h[1]], verts[h[2]], verts[h[3]],
                                                       verts[h[4]], verts[h[5]], verts[h[6]], verts[h[7]], out sj))
                            bad++;
                    }
                } else {
                    for (int tid = 0; tid < elemCount; tid++) {
                        Index4i t = _inputTets[tid];
                        if (ExactPredicates.Orient3d(verts[t.a], verts[t.b], verts[t.c], verts[t.d]) <= 0)
                            bad++;
                    }
                }
                return bad;
            }

            double TotalEnergy(double eps)
            {
                double total = 0.0;
                double theta = ShapeWeight;
                for (int ti = 0; ti < numTets; ti++) {
                    double e = EvalTetEnergy(tets[ti], x[tets[ti].V0], x[tets[ti].V1], x[tets[ti].V2], x[tets[ti].V3], eps, theta);
                    if (!IsFinite(e)) return double.PositiveInfinity;
                    total += e;
                }
                if (targetX != null && TargetWeight > 0.0) {
                    for (int vid = 0; vid < nv; vid++) {
                        if (colorOf[vid] < 0) continue;
                        double le = localEdge[vid];
                        double invL2 = 1.0 / (le * le + 1e-30);
                        Vector3d d = x[vid] - targetX[vid];
                        total += 0.5 * TargetWeight * d.LengthSquared * invL2;
                    }
                }
                return total;
            }

            void UpdateVertex(int vid, double eps, bool strictExactGuard)
            {
                int ts = vtxTetStart[vid], te = vtxTetStart[vid + 1];
                if (ts == te) return;

                double theta = ShapeWeight;
                Vector3d p = x[vid];
                double curE = 0.0;
                double gx = 0.0, gy = 0.0, gz = 0.0;
                double h00 = 0.0, h01 = 0.0, h02 = 0.0, h11 = 0.0, h12 = 0.0, h22 = 0.0;

                for (int i = ts; i < te; i++) {
                    TetRef tr = flatTets[i];
                    TetRecord rec = tets[tr.TetIdx];
                    double eTet;
                    Vector3d g;
                    double th00, th01, th02, th11, th12, th22;
                    EvalTetEnergyGradHess(rec, tr.Role, x[rec.V0], x[rec.V1], x[rec.V2], x[rec.V3], eps, theta,
                        out eTet, out g, out th00, out th01, out th02, out th11, out th12, out th22);
                    if (!IsFinite(eTet)) {
                        curE = double.PositiveInfinity;
                        continue;
                    }
                    curE += eTet;
                    gx += g.x; gy += g.y; gz += g.z;
                    h00 += th00; h01 += th01; h02 += th02;
                    h11 += th11; h12 += th12; h22 += th22;
                }

                bool pull = targetX != null && TargetWeight > 0.0;
                Vector3d tgt = pull ? targetX[vid] : Vector3d.Zero;
                double invL2 = 0.0;
                if (pull) {
                    double le = localEdge[vid];
                    invL2 = 1.0 / (le * le + 1e-30);
                    double dx = p.x - tgt.x, dy = p.y - tgt.y, dz = p.z - tgt.z;
                    curE += 0.5 * TargetWeight * (dx * dx + dy * dy + dz * dz) * invL2;
                    double w = TargetWeight * invL2;
                    gx += w * dx; gy += w * dy; gz += w * dz;
                    h00 += w; h11 += w; h22 += w;
                }

                double gNorm = Math.Sqrt(gx * gx + gy * gy + gz * gz);
                if (!IsFinite(gNorm) || gNorm <= 1e-14) return;

                double trace = h00 + h11 + h22;
                double damp = Math.Max(1e-9, 1e-4 * Math.Abs(trace));
                Vector3d step;
                if (!SolveSym3x3(h00 + damp, h01, h02, h11 + damp, h12, h22 + damp, -gx, -gy, -gz, out step) ||
                    (step.x * gx + step.y * gy + step.z * gz) >= 0.0) {
                    double invH = 1.0 / Math.Max(1e-12, trace / 3.0 + damp);
                    step = new Vector3d(-gx * invH, -gy * invH, -gz * invH);
                }

                double maxMove = 0.5 * localEdge[vid];
                double sLen = step.Length;
                if (!IsFinite(sLen) || sLen <= 1e-15) return;
                if (sLen > maxMove) step *= (maxMove / sLen);

                double alpha = 1.0;
                for (int ls = 0; ls < 10; ls++) {
                    Vector3d cand = p + alpha * step;
                    if (!IsFinite(cand)) { alpha *= 0.5; continue; }
                    if (strictExactGuard && !AllIncidentElemsValid(vid, cand)) { alpha *= 0.5; continue; }

                    double newE = 0.0;
                    bool ok = true;
                    for (int i = ts; i < te; i++) {
                        TetRef tr = flatTets[i];
                        TetRecord rec = tets[tr.TetIdx];
                        Vector3d p0 = tr.Role == 0 ? cand : x[rec.V0];
                        Vector3d p1 = tr.Role == 1 ? cand : x[rec.V1];
                        Vector3d p2 = tr.Role == 2 ? cand : x[rec.V2];
                        Vector3d p3 = tr.Role == 3 ? cand : x[rec.V3];
                        double eTet = EvalTetEnergy(rec, p0, p1, p2, p3, eps, theta);
                        if (!IsFinite(eTet)) { ok = false; break; }
                        newE += eTet;
                    }
                    if (ok && pull) {
                        Vector3d d = cand - tgt;
                        newE += 0.5 * TargetWeight * d.LengthSquared * invL2;
                    }
                    if (ok && newE <= curE + 1e-12) {
                        x[vid] = cand;
                        return;
                    }
                    alpha *= 0.5;
                }
            }

            var activeVtxBuf = new bool[nv];
            var nextVtxBuf = new bool[nv];
            bool[] BuildActiveVertexMask(bool[] invalidElemMask, int rings)
            {
                Array.Clear(activeVtxBuf, 0, nv);
                for (int eid = 0; eid < elemCount; eid++) {
                    if (!invalidElemMask[eid]) continue;
                    if (_isHex) {
                        int[] h = _inputHexes[eid];
                        for (int k = 0; k < 8; k++) activeVtxBuf[h[k]] = true;
                    } else {
                        Index4i t = _inputTets[eid];
                        activeVtxBuf[t.a] = true;
                        activeVtxBuf[t.b] = true;
                        activeVtxBuf[t.c] = true;
                        activeVtxBuf[t.d] = true;
                    }
                }
                if (rings <= 0) return activeVtxBuf;

                for (int r = 0; r < rings; r++) {
                    Array.Copy(activeVtxBuf, nextVtxBuf, nv);
                    for (int eid = 0; eid < elemCount; eid++) {
                        if (_isHex) {
                            int[] h = _inputHexes[eid];
                            bool hit = false;
                            for (int k = 0; k < 8; k++) {
                                if (activeVtxBuf[h[k]]) { hit = true; break; }
                            }
                            if (hit) {
                                for (int k = 0; k < 8; k++) nextVtxBuf[h[k]] = true;
                            }
                        } else {
                            Index4i t = _inputTets[eid];
                            if (activeVtxBuf[t.a] || activeVtxBuf[t.b] || activeVtxBuf[t.c] || activeVtxBuf[t.d]) {
                                nextVtxBuf[t.a] = true;
                                nextVtxBuf[t.b] = true;
                                nextVtxBuf[t.c] = true;
                                nextVtxBuf[t.d] = true;
                            }
                        }
                    }
                    Array.Copy(nextVtxBuf, activeVtxBuf, nv);
                }
                return activeVtxBuf;
            }

            var activeColorBuf = new List<int>();
            void SweepAllColors(double eps, bool strictExactGuard, bool[] activeMask = null)
            {
                for (int c = 0; c < numColors; c++) {
                    List<int> list = colorLists[c];
                    if (activeMask != null) {
                        activeColorBuf.Clear();
                        for (int i = 0; i < list.Count; i++) {
                            int vid = list[i];
                            if (activeMask[vid]) activeColorBuf.Add(vid);
                        }
                        list = activeColorBuf;
                    }
                    int count = list.Count;
                    if (count == 0) continue;
                    if (EnableParallel && count >= 32) {
                        gParallel.ForRange(count, idx => UpdateVertex(list[idx], eps, strictExactGuard));
                    } else {
                        for (int idx = 0; idx < count; idx++)
                            UpdateVertex(list[idx], eps, strictExactGuard);
                    }
                }
            }

            // Copy initial vertices for world-space initial invalid count
            var initVerts = new Vector3d[nv];
            for (int i = 0; i < nv; i++) initVerts[i] = _inputVertices[i];

            var result = new VolumetricUntangleResult();
            int maxColorClassSize = 0;
            for (int c = 0; c < numColors; c++) {
                if (colorLists[c].Count > maxColorClassSize)
                    maxColorClassSize = colorLists[c].Count;
            }
            result.VertexColors = colorOf;
            result.MaxColorClassSize = maxColorClassSize;
            result.InitialInvalidElements = CountInvalidWorld(initVerts);

            var invalidElem = new bool[elemCount];
            double minDetStart;
            int badWork = CountInvalidWorking(out minDetStart, invalidElem);
            double epsStart = InitialEpsilon > 0.0
                ? InitialEpsilon
                : Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -minDetStart)) * 0.5);
            if (epsStart < MinimumEpsilon) epsStart = MinimumEpsilon;

            result.InitialEnergy = TotalEnergy(badWork > 0 ? epsStart : 0.0);

            bool cancelled = false;
            // Phase 1: Regularized continuation while any element is invalid
            if (badWork > 0 && numColors > 0) {
                double eps = epsStart;
                var xStageStart = new Vector3d[nv];
                double stagDispThresh = 1e-4 * charLen;
                int bestBadWork = badWork;
                double bestMinDet = minDetStart;
                int stagnantStages = 0;

                for (int stage = 0; stage < MaxStages; stage++) {
                    if (CancelF != null && CancelF()) { cancelled = true; break; }
                    for (int i = 0; i < nv; i++) {
                        if (colorOf[i] >= 0) xStageStart[i] = x[i];
                    }

                    bool[] activeMask = (stage >= 2 && (stage & 3) != 0 && (long)badWork * 4L < elemCount)
                        ? BuildActiveVertexMask(invalidElem, 2)
                        : null;
                    bool usedActiveMask = activeMask != null;

                    result.StagesUsed++;
                    for (int sw = 0; sw < SweepsPerStage; sw++) {
                        if (CancelF != null && CancelF()) { cancelled = true; break; }
                        SweepAllColors(eps, false, activeMask);
                        result.SweepsUsed++;
                    }
                    if (cancelled) break;
                    double minDetNow;
                    badWork = CountInvalidWorking(out minDetNow, invalidElem);
                    if (badWork == 0) break;

                    // Reuses activeVtxBuf; do not dereference activeMask past this line.
                    bool[] badVerts = BuildActiveVertexMask(invalidElem, 0);
                    double maxBadDisp = 0.0;
                    for (int i = 0; i < nv; i++) {
                        if (colorOf[i] < 0 || !badVerts[i]) continue;
                        Vector3d d = x[i] - xStageStart[i];
                        double mx = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                        if (mx > maxBadDisp) maxBadDisp = mx;
                    }

                    bool improvedBad = badWork < bestBadWork;
                    if (improvedBad) bestBadWork = badWork;
                    // Only count minDet progress while deeply inverted (< -1e-2); near 0^- a pinned coplanar boundary
                    // shrinks minDet ~ -eps every stage without ever becoming valid. Update the anchor only when a
                    // >=10% improvement (or sign crossing) occurs so steady smaller gains accumulate instead of
                    // moving the goalpost.
                    bool improvedDet = bestMinDet < -1e-2 && minDetNow > bestMinDet * 0.90;
                    if (improvedDet || (bestMinDet < 0.0 && minDetNow >= 0.0)) bestMinDet = minDetNow;

                    if (!improvedBad && !improvedDet && (bestMinDet < 0.0 || maxBadDisp <= stagDispThresh)) {
                        stagnantStages++;
                        if (stagnantStages >= 3 && !usedActiveMask) break;
                    } else {
                        stagnantStages = 0;
                    }
                    eps = Math.Max(MinimumEpsilon, Math.Min(eps * 0.5, Math.Sqrt(Math.Max(0.0, -minDetNow)) * 0.25 + MinimumEpsilon));
                }
            }

            // Phase 2: Exact-guarded polish once all elements are valid
            if (!cancelled && badWork == 0 && numColors > 0) {
                for (int sw = 0; sw < PolishSweeps; sw++) {
                    if (CancelF != null && CancelF()) { cancelled = true; break; }
                    SweepAllColors(0.0, true, null);
                    result.SweepsUsed++;
                }
            }

            if (cancelled) {
                result.Status = VolumetricUntangleStatus.Cancelled;
                result.Error = "cancelled by caller";
                Result = result;
                return result;
            }

            // Restore world coordinates; preserve exact original doubles for pinned and unused vertices
            var outVerts = new Vector3d[nv];
            for (int i = 0; i < nv; i++) {
                if (!used[i] || pinned[i]) {
                    outVerts[i] = _inputVertices[i];
                } else {
                    Vector3d world = origin + ScaleVec(x[i], scaleExp);
                    if (!IsFinite(world)) {
                        result.Status = VolumetricUntangleStatus.NonFiniteResult;
                        result.Error = "non-finite restored vertex " + i;
                        result.Vertices = outVerts;
                        Result = result;
                        return result;
                    }
                    outVerts[i] = world;
                }
            }

            result.Vertices = outVerts;
            result.FinalInvalidElements = CountInvalidWorld(outVerts);
            result.FinalEnergy = TotalEnergy(result.FinalInvalidElements == 0 ? 0.0 : MinimumEpsilon);

            if (_isHex) {
                HexQualityStatistics stats = HexMeshQuality.Measure(outVerts, _inputHexes);
                result.MinScaledJacobian = stats.MinScaledJacobian;
            }

            if (_sourceTetMesh != null) {
                var outTet = new TetMesh3();
                outTet.Vertices.AddRange(outVerts);
                outTet.Tets.AddRange(_sourceTetMesh.Tets);
                outTet.BoundaryTriangles.AddRange(_sourceTetMesh.BoundaryTriangles);
                result.TetMesh = outTet;
            }

            if (result.FinalInvalidElements > 0) {
                result.Status = VolumetricUntangleStatus.InvertedElements;
                result.Error = result.FinalInvalidElements + " element(s) remain invalid under exact orientation checks";
            } else {
                result.Status = VolumetricUntangleStatus.Success;
            }

            Result = result;
            return result;
        }

        static void EvalChi(double det, double eps, out double r, out double chi)
        {
            if (eps <= 0.0) {
                r = det;
                chi = det;
                return;
            }
            double a = Math.Abs(det);
            double b = 2.0 * eps;
            double m = a > b ? a : b;
            double sa = a / m;
            double sb = b / m;
            r = m * Math.Sqrt(sa * sa + sb * sb);
            chi = det >= 0.0 ? 0.5 * (det + r) : (2.0 * eps * eps) / (r - det);
        }

        static double EvalTetEnergy(
            in TetRecord rec,
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            double eps, double theta)
        {
            Vector3d e0 = p1 - p0;
            Vector3d e1 = p2 - p0;
            Vector3d e2 = p3 - p0;
            Vector3d j0 = e0 * rec.M00 + e1 * rec.M10 + e2 * rec.M20;
            Vector3d j1 = e0 * rec.M01 + e1 * rec.M11 + e2 * rec.M21;
            Vector3d j2 = e0 * rec.M02 + e1 * rec.M12 + e2 * rec.M22;

            double det = j0.Dot(j1.Cross(j2));
            if (eps <= 0.0 && det <= 0.0) return double.PositiveInfinity;
            double r, chi;
            EvalChi(det, eps, out r, out chi);
            if (!(chi > 1e-30) || !IsFinite(chi)) return double.PositiveInfinity;

            double frob2 = j0.LengthSquared + j1.LengthSquared + j2.LengthSquared;
            double cb = DeterministicCbrtPositive(chi);
            double chi23 = cb * cb;
            double invChi = 1.0 / chi;
            return theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) * 0.5 * invChi);
        }

        static void EvalTetEnergyGradHess(
            in TetRecord rec, int role,
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            double eps, double theta,
            out double energy, out Vector3d grad,
            out double h00, out double h01, out double h02,
            out double h11, out double h12, out double h22)
        {
            Vector3d e0 = p1 - p0;
            Vector3d e1 = p2 - p0;
            Vector3d e2 = p3 - p0;
            Vector3d j0 = e0 * rec.M00 + e1 * rec.M10 + e2 * rec.M20;
            Vector3d j1 = e0 * rec.M01 + e1 * rec.M11 + e2 * rec.M21;
            Vector3d j2 = e0 * rec.M02 + e1 * rec.M12 + e2 * rec.M22;

            Vector3d c0 = j1.Cross(j2);
            Vector3d c1 = j2.Cross(j0);
            Vector3d c2 = j0.Cross(j1);
            double det = j0.Dot(c0);

            if (eps <= 0.0 && det <= 0.0) {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }

            double r, chi;
            EvalChi(det, eps, out r, out chi);
            if (!(chi > 1e-30) || !IsFinite(chi)) {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }

            double dchi = eps <= 0.0 ? 1.0 : (chi / r);
            double epsOverR = eps <= 0.0 ? 0.0 : (eps / r);
            double ddchi = eps <= 0.0 ? 0.0 : (2.0 * epsOverR * epsOverR / r);

            double frob2 = j0.LengthSquared + j1.LengthSquared + j2.LengthSquared;
            double cb = DeterministicCbrtPositive(chi);
            double chi23 = cb * cb;
            double invChi = 1.0 / chi;

            energy = theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) * 0.5 * invChi);

            double eF = theta / (3.0 * chi23);
            double eD = theta * (-(2.0 / 9.0) * frob2 * invChi / chi23 * dchi)
                      + (1.0 - theta) * (det * invChi - (1.0 + det * det) * 0.5 * invChi * invChi * dchi);
            double eFd = -(2.0 / 9.0) * theta * invChi / chi23 * dchi;
            double eDd = theta * frob2 * (2.0 / 9.0) * ((5.0 / 3.0) * dchi * dchi * invChi * invChi / chi23 - ddchi * invChi / chi23)
                       + (1.0 - theta) * (invChi - 2.0 * det * dchi * invChi * invChi
                                          + (1.0 + det * det) * (dchi * dchi * invChi * invChi * invChi - 0.5 * ddchi * invChi * invChi));

            double w0, w1, w2;
            if (role == 1) { w0 = rec.M00; w1 = rec.M01; w2 = rec.M02; }
            else if (role == 2) { w0 = rec.M10; w1 = rec.M11; w2 = rec.M12; }
            else if (role == 3) { w0 = rec.M20; w1 = rec.M21; w2 = rec.M22; }
            else {
                w0 = -(rec.M00 + rec.M10 + rec.M20);
                w1 = -(rec.M01 + rec.M11 + rec.M21);
                w2 = -(rec.M02 + rec.M12 + rec.M22);
            }

            Vector3d u = w0 * j0 + w1 * j1 + w2 * j2;
            Vector3d v = w0 * c0 + w1 * c1 + w2 * c2;
            grad = 2.0 * eF * u + eD * v;

            double a = 2.0 * eF * (w0 * w0 + w1 * w1 + w2 * w2);
            double b = 2.0 * eFd;
            double cPos = Math.Max(eDd, b * b * u.LengthSquared / (a + 1e-30));

            h00 = a + 2.0 * b * u.x * v.x + cPos * v.x * v.x;
            h11 = a + 2.0 * b * u.y * v.y + cPos * v.y * v.y;
            h22 = a + 2.0 * b * u.z * v.z + cPos * v.z * v.z;
            h01 = b * (u.x * v.y + u.y * v.x) + cPos * v.x * v.y;
            h02 = b * (u.x * v.z + u.z * v.x) + cPos * v.x * v.z;
            h12 = b * (u.y * v.z + u.z * v.y) + cPos * v.y * v.z;
        }
    }
}
