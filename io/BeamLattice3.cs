#nullable enable
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// End-cap mode for beams in a 3MF beam lattice (<c>b:beamlattice</c>,
    /// 3MF Beam Lattice Extension Specification).
    /// </summary>
    public enum BeamLatticeCapMode
    {
        /// <summary>Hemispherical cap extending by the endpoint radius along the beam axis.</summary>
        Hemisphere = 0,
        /// <summary>Full spherical cap centered at the endpoint (tangent frustum when both ends are spherical).</summary>
        Sphere = 1,
        /// <summary>Flat disc cap perpendicular to the beam axis at the endpoint.</summary>
        Butt = 2
    }

    /// <summary>
    /// A single tapered cylindrical beam connecting two node indices of a <see cref="BeamLattice3"/>.
    /// </summary>
    public readonly struct BeamLatticeBeam : IEquatable<BeamLatticeBeam>
    {
        /// <summary>Index of the first node in <see cref="BeamLattice3.Nodes"/>.</summary>
        public readonly int V1;
        /// <summary>Index of the second node in <see cref="BeamLattice3.Nodes"/>.</summary>
        public readonly int V2;
        /// <summary>Radius at node <see cref="V1"/> (must be finite and strictly positive).</summary>
        public readonly double R1;
        /// <summary>Radius at node <see cref="V2"/> (must be finite and strictly positive).</summary>
        public readonly double R2;
        /// <summary>Optional cap override at node <see cref="V1"/>; null inherits <see cref="BeamLattice3.DefaultCapMode"/>.</summary>
        public readonly BeamLatticeCapMode? Cap1;
        /// <summary>Optional cap override at node <see cref="V2"/>; null inherits <see cref="BeamLattice3.DefaultCapMode"/>.</summary>
        public readonly BeamLatticeCapMode? Cap2;

        /// <summary>
        /// Construct a beam connecting <paramref name="v1"/> and <paramref name="v2"/> with radii
        /// <paramref name="r1"/> and <paramref name="r2"/> and optional per-end cap overrides.
        /// </summary>
        public BeamLatticeBeam(
            int v1,
            int v2,
            double r1,
            double r2,
            BeamLatticeCapMode? cap1 = null,
            BeamLatticeCapMode? cap2 = null)
        {
            V1 = v1;
            V2 = v2;
            R1 = r1;
            R2 = r2;
            Cap1 = cap1;
            Cap2 = cap2;
        }

        /// <summary>Value equality across node indices, exact radius bits, and optional cap overrides.</summary>
        public bool Equals(BeamLatticeBeam other)
        {
            return V1 == other.V1
                && V2 == other.V2
                && BitConverter.DoubleToInt64Bits(R1) == BitConverter.DoubleToInt64Bits(other.R1)
                && BitConverter.DoubleToInt64Bits(R2) == BitConverter.DoubleToInt64Bits(other.R2)
                && Cap1 == other.Cap1
                && Cap2 == other.Cap2;
        }

        /// <inheritdoc />
        public override bool Equals(object? obj)
        {
            return obj is BeamLatticeBeam other && Equals(other);
        }

        /// <inheritdoc />
        public override int GetHashCode()
        {
            unchecked {
                int h = 17;
                h = h * 31 + V1;
                h = h * 31 + V2;
                long b1 = BitConverter.DoubleToInt64Bits(R1);
                long b2 = BitConverter.DoubleToInt64Bits(R2);
                h = h * 31 + (int)(b1 ^ (b1 >> 32));
                h = h * 31 + (int)(b2 ^ (b2 >> 32));
                h = h * 31 + (Cap1.HasValue ? (int)Cap1.Value + 1 : 0);
                h = h * 31 + (Cap2.HasValue ? (int)Cap2.Value + 1 : 0);
                return h;
            }
        }

        /// <summary>Equality operator.</summary>
        public static bool operator ==(BeamLatticeBeam left, BeamLatticeBeam right) { return left.Equals(right); }

        /// <summary>Inequality operator.</summary>
        public static bool operator !=(BeamLatticeBeam left, BeamLatticeBeam right) { return !left.Equals(right); }

        /// <inheritdoc />
        public override string ToString()
        {
            return "Beam(" + V1 + "->" + V2 + ", r=" + MeshIOUtil.FormatDouble(R1) + "/" + MeshIOUtil.FormatDouble(R2) + ")";
        }
    }

    /// <summary>
    /// 3MF Beam Lattice representation (<c>b:beamlattice</c>,
    /// https://github.com/3MFConsortium/spec_beam_lattice) storing nodes, tapered beams,
    /// default radius/cap parameters, and a deterministic, power-of-two scale-safe tessellator
    /// (<see cref="ToDMesh3"/>) built on <see cref="CoreMath"/>.
    /// </summary>
    public sealed class BeamLattice3
    {
        /// <summary>Minimum radial segment count enforced by <see cref="ToDMesh3"/>.</summary>
        public const int MinRadialSegments = 3;
        /// <summary>Maximum radial segment count enforced by <see cref="ToDMesh3"/>.</summary>
        public const int MaxRadialSegments = 128;
        /// <summary>Maximum number of output triangles allowed by <see cref="ToDMesh3"/>.</summary>
        public const long MaxTessellatedTriangles = 50000000;

        const double TwoPi = 6.283185307179586476925286766559;
        const double HalfPi = 1.5707963267948966192313216916398;

        /// <summary>Node coordinates referenced by <see cref="BeamLatticeBeam.V1"/> and <see cref="BeamLatticeBeam.V2"/>.</summary>
        public List<Vector3d> Nodes { get; }

        /// <summary>Beams connecting pairs of nodes.</summary>
        public List<BeamLatticeBeam> Beams { get; }

        /// <summary>
        /// Minimum beam length; beams strictly shorter than this value are omitted during <see cref="ToDMesh3"/>.
        /// Defaults to 0 so uniformly downscaled lattices are not dropped unexpectedly.
        /// </summary>
        public double MinLength { get; set; }

        /// <summary>Default beam radius (used when parsing omitted <c>r1</c> attributes in 3MF XML).</summary>
        public double DefaultRadius { get; set; } = 1.0;

        /// <summary>Default end-cap mode (3MF Beam Lattice spec default is <see cref="BeamLatticeCapMode.Sphere"/>).</summary>
        public BeamLatticeCapMode DefaultCapMode { get; set; } = BeamLatticeCapMode.Sphere;

        /// <summary>Create an empty beam lattice with default parameters.</summary>
        public BeamLattice3()
        {
            Nodes = new List<Vector3d>();
            Beams = new List<BeamLatticeBeam>();
        }

        /// <summary>Create a beam lattice initialized with copies of <paramref name="nodes"/> and <paramref name="beams"/>.</summary>
        public BeamLattice3(IEnumerable<Vector3d> nodes, IEnumerable<BeamLatticeBeam> beams)
        {
            if (nodes == null)
                throw new ArgumentNullException(nameof(nodes));
            if (beams == null)
                throw new ArgumentNullException(nameof(beams));
            Nodes = new List<Vector3d>(nodes);
            Beams = new List<BeamLatticeBeam>(beams);
        }

        /// <summary>Returns true if <paramref name="mode"/> is one of the defined <see cref="BeamLatticeCapMode"/> values.</summary>
        public static bool IsValidCapMode(BeamLatticeCapMode mode)
        {
            return mode == BeamLatticeCapMode.Hemisphere
                || mode == BeamLatticeCapMode.Sphere
                || mode == BeamLatticeCapMode.Butt;
        }

        /// <summary>
        /// Validate lattice parameters, node finiteness, beam vertex indices, radii, and cap modes.
        /// Returns an empty string when valid, or a human-readable reason for the first defect found.
        /// </summary>
        public string Validate()
        {
            if (!MathUtil.IsFinite(MinLength) || MinLength < 0.0)
                return "BeamLattice3.MinLength must be finite and non-negative";
            if (!MathUtil.IsFinite(DefaultRadius) || DefaultRadius <= 0.0)
                return "BeamLattice3.DefaultRadius must be finite and strictly positive";
            if (!IsValidCapMode(DefaultCapMode))
                return "BeamLattice3.DefaultCapMode is not a valid BeamLatticeCapMode";

            int nodeCount = Nodes.Count;
            for (int i = 0; i < nodeCount; ++i) {
                Vector3d p = Nodes[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return "BeamLattice3 node " + i + " contains a non-finite coordinate";
            }

            for (int i = 0; i < Beams.Count; ++i) {
                BeamLatticeBeam b = Beams[i];
                if (b.V1 < 0 || b.V1 >= nodeCount || b.V2 < 0 || b.V2 >= nodeCount)
                    return "BeamLattice3 beam " + i + " has out-of-range node index (" + b.V1 + ", " + b.V2 + ")";
                if (b.V1 == b.V2)
                    return "BeamLattice3 beam " + i + " references the same node twice (" + b.V1 + ")";
                if (!MathUtil.IsFinite(b.R1) || b.R1 <= 0.0 || !MathUtil.IsFinite(b.R2) || b.R2 <= 0.0)
                    return "BeamLattice3 beam " + i + " has a non-finite or non-positive radius";
                if (b.Cap1.HasValue && !IsValidCapMode(b.Cap1.Value))
                    return "BeamLattice3 beam " + i + " has an invalid Cap1 value";
                if (b.Cap2.HasValue && !IsValidCapMode(b.Cap2.Value))
                    return "BeamLattice3 beam " + i + " has an invalid Cap2 value";
            }
            return string.Empty;
        }

        /// <summary>
        /// Tessellate every beam into a closed, watertight, outward-oriented tapered cylinder with its end caps.
        /// Uses <see cref="CoreMath.Cos"/>, <see cref="CoreMath.Sin"/>, <see cref="CoreMath.Atan2"/>, and
        /// power-of-two scaling (<see cref="CoreMath.Ldexp"/>) so results are deterministic across runtimes
        /// and exact under power-of-two coordinate/radius scaling.
        /// <para>
        /// <paramref name="radialSegments"/> is clamped to [<see cref="MinRadialSegments"/>, <see cref="MaxRadialSegments"/>].
        /// Zero-length beams (<c>p1 == p2</c>) and beams strictly shorter than <see cref="MinLength"/> are skipped.
        /// When both ends use <see cref="BeamLatticeCapMode.Sphere"/>, the exact C1-tangent envelope of both spheres
        /// and the frustum is emitted (or the single enclosing sphere when one sphere contains the other);
        /// mixed <see cref="BeamLatticeCapMode.Sphere"/> + <see cref="BeamLatticeCapMode.Butt"/> or
        /// <see cref="BeamLatticeCapMode.Hemisphere"/> renders the rounded end as a hemisphere joined at the endpoint
        /// so the profile stays strictly monotonic along the beam axis.
        /// Each beam is emitted as a separate closed, watertight manifold component (no boolean union is performed);
        /// joined beams cross themselves at nodes/joints, so pass the mesh through <see cref="SolidBooleanPipeline"/>
        /// before using a multi-beam lattice as a single solid.
        /// Throws <see cref="InvalidOperationException"/> if <see cref="Validate"/> fails, a radius underflows relative
        /// to the beam length, an emitted coordinate overflows to non-finite, or the triangle count exceeds
        /// <see cref="MaxTessellatedTriangles"/>; throws <see cref="OperationCanceledException"/> when
        /// <paramref name="cancel"/> is signalled.
        /// </para>
        /// </summary>
        public DMesh3 ToDMesh3(int radialSegments = 12, ProgressCancel? cancel = null)
        {
            DMesh3? mesh;
            string error;
            if (!TryToDMesh3(radialSegments, MaxTessellatedTriangles, long.MaxValue, long.MaxValue, cancel, out mesh, out error))
                throw new InvalidOperationException(error);
            return mesh!;
        }

        // Bounded internal entry point used by ThreeMFReader so MaxTriangles/MaxVertices/MaxElements are enforced before allocating.
        internal bool TryToDMesh3(
            int radialSegments,
            long maxOutputTriangles,
            long maxOutputVertices,
            long maxOutputElements,
            ProgressCancel? cancel,
            out DMesh3? result,
            out string error)
        {
            result = null;
            string validationError = Validate();
            if (validationError.Length != 0) {
                error = validationError;
                return false;
            }
            if (cancel != null && cancel.Cancelled())
                throw new OperationCanceledException("BeamLattice3.ToDMesh3 was cancelled");

            if (radialSegments < MinRadialSegments)
                radialSegments = MinRadialSegments;
            else if (radialSegments > MaxRadialSegments)
                radialSegments = MaxRadialSegments;

            int capRings = Math.Max(2, (radialSegments + 3) / 4);
            long beamVertBound = 2L + 2L * capRings * radialSegments;
            long beamTriBound = (long)radialSegments * (2L + 4L * capRings);
            long beamElemBound = beamVertBound + beamTriBound;

            double[] cosTable = new double[radialSegments];
            double[] sinTable = new double[radialSegments];
            for (int i = 0; i < radialSegments; ++i) {
                double theta = TwoPi * i / radialSegments;
                cosTable[i] = CoreMath.Cos(theta);
                sinTable[i] = CoreMath.Sin(theta);
            }

            DMesh3 mesh = new DMesh3(MeshComponents.None);
            long totalVertices = 0;
            long totalTriangles = 0;
            int[] ringPrev = new int[radialSegments];
            int[] ringCur = new int[radialSegments];

            for (int bi = 0; bi < Beams.Count; ++bi) {
                if (cancel != null && cancel.Cancelled())
                    throw new OperationCanceledException("BeamLattice3.ToDMesh3 was cancelled");

                if (beamTriBound > maxOutputTriangles - totalTriangles) {
                    error = maxOutputTriangles == MaxTessellatedTriangles
                        ? "BeamLattice3.ToDMesh3 exceeds MaxTessellatedTriangles (" + MaxTessellatedTriangles + ")"
                        : "BeamLattice3.ToDMesh3 exceeds MaxTriangles budget (" + maxOutputTriangles + ")";
                    return false;
                }
                if (beamVertBound > maxOutputVertices - totalVertices) {
                    error = "BeamLattice3.ToDMesh3 exceeds MaxVertices budget (" + maxOutputVertices + ")";
                    return false;
                }
                if (beamElemBound > maxOutputElements - (totalVertices + totalTriangles)) {
                    error = "BeamLattice3.ToDMesh3 exceeds MaxElements budget (" + maxOutputElements + ")";
                    return false;
                }

                BeamLatticeBeam beam = Beams[bi];
                Vector3d p1 = Nodes[beam.V1];
                Vector3d p2 = Nodes[beam.V2];
                BeamLatticeCapMode cap1 = beam.Cap1 ?? DefaultCapMode;
                BeamLatticeCapMode cap2 = beam.Cap2 ?? DefaultCapMode;

                int vertsBefore = mesh.VertexCount;
                totalTriangles += AppendBeam(mesh, p1, p2, beam.R1, beam.R2, cap1, cap2, radialSegments, capRings, cosTable, sinTable, ringPrev, ringCur);
                totalVertices += mesh.VertexCount - vertsBefore;
            }

            result = mesh;
            error = string.Empty;
            return true;
        }

        int AppendBeam(
            DMesh3 mesh,
            Vector3d p1,
            Vector3d p2,
            double r1,
            double r2,
            BeamLatticeCapMode cap1,
            BeamLatticeCapMode cap2,
            int radialSegments,
            int capRings,
            double[] cosTable,
            double[] sinTable,
            int[] ringPrev,
            int[] ringCur)
        {
            // Compute beam direction without overflow or underflow under extreme coordinate scales.
            int preShift = 0;
            double dx = p2.x - p1.x;
            double dy = p2.y - p1.y;
            double dz = p2.z - p1.z;
            if (!MathUtil.IsFinite(dx) || !MathUtil.IsFinite(dy) || !MathUtil.IsFinite(dz)) {
                int maxCoordExp = MaxCoordExponent(p1, p2);
                preShift = maxCoordExp;
                dx = CoreMath.Ldexp(p2.x, -preShift) - CoreMath.Ldexp(p1.x, -preShift);
                dy = CoreMath.Ldexp(p2.y, -preShift) - CoreMath.Ldexp(p1.y, -preShift);
                dz = CoreMath.Ldexp(p2.z, -preShift) - CoreMath.Ldexp(p1.z, -preShift);
            }

            double maxD = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
            if (maxD == 0.0)
                return 0;

            int expD = BinaryExponent(maxD);
            double udx = CoreMath.Ldexp(dx, -expD);
            double udy = CoreMath.Ldexp(dy, -expD);
            double udz = CoreMath.Ldexp(dz, -expD);
            double scaledLenD = Math.Sqrt(udx * udx + udy * udy + udz * udz);
            if (scaledLenD == 0.0)
                return 0;

            int lenExp = expD + preShift;
            if (MinLength > 0.0) {
                double trueLen = CoreMath.Ldexp(scaledLenD, lenExp);
                if (trueLen < MinLength)
                    return 0;
            }

            Vector3d axis = new Vector3d(udx / scaledLenD, udy / scaledLenD, udz / scaledLenD);
            // Deterministic right-handed orthonormal frame (u, v, axis) so u x v == +axis.
            Vector3d refAxis = Math.Abs(axis.z) < 0.9 ? Vector3d.AxisZ : Vector3d.AxisX;
            Vector3d u = NormalizeUnit(axis.Cross(refAxis));
            Vector3d v = NormalizeUnit(axis.Cross(u));

            // Scale profile length and radii by a single power of two so the largest is in [1, 2).
            int exp = Math.Max(lenExp, Math.Max(BinaryExponent(r1), BinaryExponent(r2)));
            double sL = CoreMath.Ldexp(scaledLenD, lenExp - exp);
            double sr1 = CoreMath.Ldexp(r1, -exp);
            double sr2 = CoreMath.Ldexp(r2, -exp);
            if ((sr1 == 0.0 && r1 > 0.0) || (sr2 == 0.0 && r2 > 0.0))
                throw new InvalidOperationException("BeamLattice3.ToDMesh3 beam radius underflows relative to beam length");

            // Both ends spherical: emit the exact C1-tangent envelope of sphere(p1, r1), frustum, and sphere(p2, r2).
            if (cap1 == BeamLatticeCapMode.Sphere && cap2 == BeamLatticeCapMode.Sphere) {
                double dr = sr1 - sr2;
                double sinAlpha = sL > 0.0 ? dr / sL : 1.0;
                double cosAlphaSqr = 1.0 - sinAlpha * sinAlpha;
                if (Math.Abs(dr) >= sL || sL <= MathUtil.Epsilon || cosAlphaSqr <= 1e-12) {
                    Vector3d center = sr1 >= sr2 ? p1 : p2;
                    double sr = Math.Max(sr1, sr2);
                    return AppendFullSphere(mesh, center, sr, exp, axis, u, v, radialSegments, capRings * 2, cosTable, sinTable, ringPrev, ringCur);
                }

                double cosAlpha = Math.Sqrt(cosAlphaSqr);
                double alpha = CoreMath.Atan2(sinAlpha, cosAlpha);

                int triCount = 0;
                // South pole at p1 - r1 * axis up to tangent ring at angle alpha.
                int southPole = AppendOffsetVertex(mesh, p1, axis * (-sr1), exp);
                int southRings = Math.Max(2, capRings);
                for (int ri = 1; ri <= southRings; ++ri) {
                    double phi = -HalfPi + (alpha + HalfPi) * ri / southRings;
                    double t = sr1 * CoreMath.Sin(phi);
                    double rho = sr1 * CoreMath.Cos(phi);
                    FillRing(mesh, p1, t, rho, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                    if (ri == 1)
                        triCount += ConnectBottomPole(mesh, southPole, ringCur, radialSegments);
                    else
                        triCount += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                    Swap(ref ringPrev, ref ringCur);
                }

                // North tangent ring on sphere(p2, r2) anchored at p2 to avoid overflow when p2 - p1 exceeds double.MaxValue.
                int northRings = Math.Max(2, capRings);
                for (int ri = 0; ri < northRings; ++ri) {
                    double phi = alpha + (HalfPi - alpha) * ri / northRings;
                    double tRel = sr2 * CoreMath.Sin(phi);
                    double rho = sr2 * CoreMath.Cos(phi);
                    FillRing(mesh, p2, tRel, rho, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                    // ri == 0 connects the south tangent ring directly to the north tangent ring (tapered frustum).
                    triCount += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                    Swap(ref ringPrev, ref ringCur);
                }
                int northPole = AppendOffsetVertex(mesh, p2, axis * sr2, exp);
                triCount += ConnectTopPole(mesh, northPole, ringPrev, radialSegments);
                return triCount;
            }

            // General case (Butt, Hemisphere, or mixed with Sphere): strictly monotonic t in [0, sL] with caps.
            int tris = 0;
            bool cap1Rounded = cap1 != BeamLatticeCapMode.Butt;
            bool cap2Rounded = cap2 != BeamLatticeCapMode.Butt;

            if (cap1Rounded) {
                int southPole = AppendOffsetVertex(mesh, p1, axis * (-sr1), exp);
                for (int k = capRings - 1; k >= 1; --k) {
                    double phi = HalfPi * k / capRings;
                    double t = -sr1 * CoreMath.Sin(phi);
                    double rho = sr1 * CoreMath.Cos(phi);
                    FillRing(mesh, p1, t, rho, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                    if (k == capRings - 1)
                        tris += ConnectBottomPole(mesh, southPole, ringCur, radialSegments);
                    else
                        tris += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                    Swap(ref ringPrev, ref ringCur);
                }
                FillRing(mesh, p1, 0.0, sr1, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                tris += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                Swap(ref ringPrev, ref ringCur);
            } else {
                int bottomCenter = AppendOffsetVertex(mesh, p1, Vector3d.Zero, exp);
                FillRing(mesh, p1, 0.0, sr1, exp, axis, u, v, radialSegments, cosTable, sinTable, ringPrev);
                tris += ConnectBottomPole(mesh, bottomCenter, ringPrev, radialSegments);
            }

            // Lateral frustum wall from (p1, sr1) to (p2, sr2) anchored directly at p2.
            FillRing(mesh, p2, 0.0, sr2, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
            tris += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
            Swap(ref ringPrev, ref ringCur);

            if (cap2Rounded) {
                for (int k = 1; k < capRings; ++k) {
                    double phi = HalfPi * k / capRings;
                    double tRel = sr2 * CoreMath.Sin(phi);
                    double rho = sr2 * CoreMath.Cos(phi);
                    FillRing(mesh, p2, tRel, rho, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                    tris += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                    Swap(ref ringPrev, ref ringCur);
                }
                int northPole = AppendOffsetVertex(mesh, p2, axis * sr2, exp);
                tris += ConnectTopPole(mesh, northPole, ringPrev, radialSegments);
            } else {
                int topCenter = AppendOffsetVertex(mesh, p2, Vector3d.Zero, exp);
                tris += ConnectTopPole(mesh, topCenter, ringPrev, radialSegments);
            }

            return tris;
        }

        static int AppendFullSphere(
            DMesh3 mesh,
            Vector3d center,
            double sr,
            int exp,
            Vector3d axis,
            Vector3d u,
            Vector3d v,
            int radialSegments,
            int latRings,
            double[] cosTable,
            double[] sinTable,
            int[] ringPrev,
            int[] ringCur)
        {
            int rings = Math.Max(4, latRings);
            int tris = 0;
            int southPole = AppendOffsetVertex(mesh, center, axis * (-sr), exp);
            for (int ri = 1; ri < rings; ++ri) {
                double phi = -HalfPi + 2.0 * HalfPi * ri / rings;
                double t = sr * CoreMath.Sin(phi);
                double rho = sr * CoreMath.Cos(phi);
                FillRing(mesh, center, t, rho, exp, axis, u, v, radialSegments, cosTable, sinTable, ringCur);
                if (ri == 1)
                    tris += ConnectBottomPole(mesh, southPole, ringCur, radialSegments);
                else
                    tris += ConnectRings(mesh, ringPrev, ringCur, radialSegments);
                Swap(ref ringPrev, ref ringCur);
            }
            int northPole = AppendOffsetVertex(mesh, center, axis * sr, exp);
            tris += ConnectTopPole(mesh, northPole, ringPrev, radialSegments);
            return tris;
        }

        static void FillRing(
            DMesh3 mesh,
            Vector3d origin,
            double t,
            double rho,
            int exp,
            Vector3d axis,
            Vector3d u,
            Vector3d v,
            int radialSegments,
            double[] cosTable,
            double[] sinTable,
            int[] ring)
        {
            Vector3d axial = axis * t;
            for (int i = 0; i < radialSegments; ++i) {
                Vector3d offset = axial + u * (rho * cosTable[i]) + v * (rho * sinTable[i]);
                ring[i] = AppendOffsetVertex(mesh, origin, offset, exp);
            }
        }

        static int AppendOffsetVertex(DMesh3 mesh, Vector3d origin, Vector3d scaledOffset, int exp)
        {
            double x = origin.x + CoreMath.Ldexp(scaledOffset.x, exp);
            double y = origin.y + CoreMath.Ldexp(scaledOffset.y, exp);
            double z = origin.z + CoreMath.Ldexp(scaledOffset.z, exp);
            if (!MathUtil.IsFinite(x) || !MathUtil.IsFinite(y) || !MathUtil.IsFinite(z))
                throw new InvalidOperationException("BeamLattice3.ToDMesh3 produced a non-finite vertex coordinate");
            return mesh.AppendVertex(new Vector3d(x, y, z));
        }

        static int ConnectBottomPole(DMesh3 mesh, int pole, int[] ring, int n)
        {
            for (int i = 0; i < n; ++i) {
                int next = (i + 1) % n;
                int tid = mesh.AppendTriangle(pole, ring[next], ring[i]);
                if (tid < 0)
                    throw new InvalidOperationException("BeamLattice3.ToDMesh3 failed to append bottom cap triangle");
            }
            return n;
        }

        static int ConnectTopPole(DMesh3 mesh, int pole, int[] ring, int n)
        {
            for (int i = 0; i < n; ++i) {
                int next = (i + 1) % n;
                int tid = mesh.AppendTriangle(pole, ring[i], ring[next]);
                if (tid < 0)
                    throw new InvalidOperationException("BeamLattice3.ToDMesh3 failed to append top cap triangle");
            }
            return n;
        }

        static int ConnectRings(DMesh3 mesh, int[] ringA, int[] ringB, int n)
        {
            for (int i = 0; i < n; ++i) {
                int next = (i + 1) % n;
                int t1 = mesh.AppendTriangle(ringA[i], ringA[next], ringB[next]);
                int t2 = mesh.AppendTriangle(ringA[i], ringB[next], ringB[i]);
                if (t1 < 0 || t2 < 0)
                    throw new InvalidOperationException("BeamLattice3.ToDMesh3 failed to append cylinder wall triangle");
            }
            return 2 * n;
        }

        static Vector3d NormalizeUnit(Vector3d d)
        {
            double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
            if (m == 0.0)
                return Vector3d.AxisX;
            int e = BinaryExponent(m);
            double x = CoreMath.Ldexp(d.x, -e);
            double y = CoreMath.Ldexp(d.y, -e);
            double z = CoreMath.Ldexp(d.z, -e);
            double len = Math.Sqrt(x * x + y * y + z * z);
            return new Vector3d(x / len, y / len, z / len);
        }

        static int MaxCoordExponent(Vector3d a, Vector3d b)
        {
            double m = Math.Max(
                Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z))),
                Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z))));
            return m == 0.0 ? 0 : BinaryExponent(m);
        }

        // Exact floor(log2(v)) for positive finite IEEE-754 double v (handles normals and subnormals; netstandard2.0/net48 safe).
        internal static int BinaryExponent(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int rawExp = (int)((bits >> 52) & 0x7FF);
            if (rawExp != 0)
                return rawExp - 1023;
            // Subnormal: multiply by 2^54 to lift into normal range before reading exponent bits.
            double norm = v * 18014398509481984.0;
            long nbits = BitConverter.DoubleToInt64Bits(norm);
            return (int)((nbits >> 52) & 0x7FF) - 1023 - 54;
        }

        static void Swap(ref int[] a, ref int[] b)
        {
            int[] tmp = a;
            a = b;
            b = tmp;
        }
    }
}
