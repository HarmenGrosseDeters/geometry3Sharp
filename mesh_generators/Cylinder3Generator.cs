using System;

namespace g3
{
    /// <summary>
    /// Experimental: the class may change. Generates a double-precision cylinder, frustum, or cone along an arbitrary
    /// 3D axis (<see cref="Origin"/>, <see cref="Axis"/>, optional <see cref="ReferenceDirection"/> or <see cref="SetFrame"/>).
    /// Supports capped solids and uncapped tubes, centered or base-anchored placement, and apothem (inscribed) radius mode
    /// (<see cref="UseApothem"/>) so flat side walls lie at an exact perpendicular distance from the axis.
    /// Triangle groups are assigned as: 1 = side surface, 2 = base cap, 3 = top cap. With <see cref="NoSharedVertices"/> false a
    /// rim vertex carries the side's normal, at a right angle to the cap for equal radii, more for a cone.
    /// </summary>
    public class Cylinder3Generator : MeshGenerator
    {
        /// <summary>Radius at the base (or apothem when <see cref="UseApothem"/> is true). Must be finite and &gt;= 0.</summary>
        public double BaseRadius = 1.0;

        /// <summary>Radius at the top (or apothem when <see cref="UseApothem"/> is true). Must be finite and &gt;= 0.</summary>
        public double TopRadius = 1.0;

        /// <summary>Height along <see cref="Axis"/>. Must be finite and &gt; 0.</summary>
        public double Height = 1.0;

        /// <summary>Anchor point in 3D space (base center when <see cref="Centered"/> is false, midpoint when true).</summary>
        public Vector3d Origin = Vector3d.Zero;

        /// <summary>Axis direction of the cylinder (normalized during <see cref="Generate"/>). Defaults to +Z.</summary>
        public Vector3d Axis = Vector3d.AxisZ;

        /// <summary>
        /// Optional radial reference direction defining angle 0 around <see cref="Axis"/>.
        /// If zero or parallel to <see cref="Axis"/>, a deterministic perpendicular vector is chosen automatically.
        /// </summary>
        public Vector3d ReferenceDirection = Vector3d.Zero;

        /// <summary>
        /// When true, <see cref="BaseRadius"/> and <see cref="TopRadius"/> specify the apothem (inscribed radius, i.e.
        /// perpendicular distance from the axis to the flat side faces); vertices are placed at radius / cos(pi / Slices).
        /// </summary>
        public bool UseApothem = false;

        /// <summary>When true, add bottom and top end caps (where the corresponding radius is &gt; 0) to form a closed solid.</summary>
        public bool Capped = true;

        /// <summary>Number of angular segments around the circumference. Must be &gt;= 3.</summary>
        public int Slices = 32;

        /// <summary>When true, duplicate seam and cap vertices for sharp normals and continuous UVs (resulting mesh is not closed).</summary>
        public bool NoSharedVertices = false;

        /// <summary>When true, span [-Height/2, +Height/2] around <see cref="Origin"/>; when false, span [0, Height].</summary>
        public bool Centered = false;

        /// <summary>Set <see cref="Origin"/>, <see cref="Axis"/> (from <see cref="Frame3d.Z"/>), and <see cref="ReferenceDirection"/> (from <see cref="Frame3d.X"/>).</summary>
        public Cylinder3Generator SetFrame(Frame3d frame)
        {
            Origin = frame.Origin;
            Axis = frame.Z;
            ReferenceDirection = frame.X;
            return this;
        }

        /// <summary>Generate the cylinder, frustum, or cone mesh arrays and return this generator.</summary>
        public override MeshGenerator Generate()
        {
            if (Slices < 3)
                throw new ArgumentOutOfRangeException(nameof(Slices), "Slices must be at least 3.");
            if (!MathUtil.IsFinite(Height) || Height <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(Height), "Height must be finite and positive.");
            if (!MathUtil.IsFinite(BaseRadius) || BaseRadius < 0.0)
                throw new ArgumentOutOfRangeException(nameof(BaseRadius), "BaseRadius must be finite and non-negative.");
            if (!MathUtil.IsFinite(TopRadius) || TopRadius < 0.0)
                throw new ArgumentOutOfRangeException(nameof(TopRadius), "TopRadius must be finite and non-negative.");
            if (BaseRadius == 0.0 && TopRadius == 0.0)
                throw new ArgumentException("At least one of BaseRadius and TopRadius must be positive.");
            if (!Origin.IsFinite)
                throw new ArgumentException("Origin must be finite.", nameof(Origin));
            if (!Axis.IsFinite)
                throw new ArgumentException("Axis must be finite.", nameof(Axis));
            if (!ReferenceDirection.IsFinite)
                throw new ArgumentException("ReferenceDirection must be finite.", nameof(ReferenceDirection));

            if (!TrySafeNormalize(Axis, out Vector3d w))
                throw new ArgumentException("Axis must be non-zero.", nameof(Axis));

            BuildBasis(w, ReferenceDirection, out Vector3d u, out Vector3d v);

            double apothemScale = UseApothem ? (1.0 / Math.Cos(Math.PI / Slices)) : 1.0;
            double rBase = BaseRadius * apothemScale;
            double rTop = TopRadius * apothemScale;

            bool hasBase = rBase > 0.0;
            bool hasTop = rTop > 0.0;
            bool capBase = Capped && hasBase;
            bool capTop = Capped && hasTop;

            Vector3d baseOrigin = Centered ? (Origin - (0.5 * Height) * w) : Origin;
            Vector3d topOrigin = Centered ? (Origin + (0.5 * Height) * w) : (Origin + Height * w);

            // Precompute angular unit circle points in double precision.
            double[] cosTable = new double[Slices];
            double[] sinTable = new double[Slices];
            double dTheta = (2.0 * Math.PI) / Slices;
            for (int k = 0; k < Slices; ++k) {
                double a = k * dTheta;
                cosTable[k] = Math.Cos(a);
                sinTable[k] = Math.Sin(a);
            }

            // Compute outward side slope normal component along axis for frustum/cone shading (overflow/underflow safe).
            double dr = rBase - rTop;
            double slopeScale = Math.Max(Height, Math.Abs(dr));
            double hUnit = Height / slopeScale;
            double drUnit = dr / slopeScale;
            double slopeLen = Math.Sqrt(hUnit * hUnit + drUnit * drUnit);
            double nRadial = hUnit / slopeLen;
            double nAxial = drUnit / slopeLen;

            int ringVerts = NoSharedVertices ? (Slices + 1) : Slices;

            // Count vertices and triangles deterministically before allocation.
            int nSideVerts;
            int nSideTris;
            if (hasBase && hasTop) {
                nSideVerts = 2 * ringVerts;
                nSideTris = 2 * Slices;
            } else {
                // Pointed cone: one ring + apex (or one apex per slice when NoSharedVertices).
                nSideVerts = ringVerts + (NoSharedVertices ? Slices : 1);
                nSideTris = Slices;
            }

            int nBaseCapVerts = capBase ? (NoSharedVertices ? (Slices + 1) : 1) : 0;
            int nTopCapVerts = capTop ? (NoSharedVertices ? (Slices + 1) : 1) : 0;
            int nBaseCapTris = capBase ? Slices : 0;
            int nTopCapTris = capTop ? Slices : 0;

            vertices = new VectorArray3d(nSideVerts + nBaseCapVerts + nTopCapVerts);
            normals = new VectorArray3f(vertices.Count);
            uv = new VectorArray2f(vertices.Count);
            triangles = new IndexArray3i(nSideTris + nBaseCapTris + nTopCapTris);
            groups = new int[triangles.Count];

            int vi = 0;
            int ti = 0;
            bool flip = Clockwise;

            int baseRingStart = -1;
            int topRingStart = -1;

            if (hasBase && hasTop) {
                baseRingStart = vi;
                for (int k = 0; k < ringVerts; ++k) {
                    int idx = k % Slices;
                    Vector3d radial = cosTable[idx] * u + sinTable[idx] * v;
                    Vector3d sn = nRadial * radial + nAxial * w;
                    vertices[vi] = baseOrigin + rBase * radial;
                    normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                    uv[vi] = new Vector2f((float)k / Slices, 0.0f);
                    vi++;
                }

                topRingStart = vi;
                for (int k = 0; k < ringVerts; ++k) {
                    int idx = k % Slices;
                    Vector3d radial = cosTable[idx] * u + sinTable[idx] * v;
                    Vector3d sn = nRadial * radial + nAxial * w;
                    vertices[vi] = topOrigin + rTop * radial;
                    normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                    uv[vi] = new Vector2f((float)k / Slices, 1.0f);
                    vi++;
                }

                for (int k = 0; k < Slices; ++k) {
                    int kNext = NoSharedVertices ? (k + 1) : ((k + 1) % Slices);
                    int b0 = baseRingStart + k;
                    int b1 = baseRingStart + kNext;
                    int t0 = topRingStart + k;
                    int t1 = topRingStart + kNext;

                    groups[ti] = 1;
                    triangles.Set(ti++, b0, b1, t1, flip);
                    groups[ti] = 1;
                    triangles.Set(ti++, b0, t1, t0, flip);
                }
            } else if (hasBase) {
                // Top-pointed cone (TopRadius == 0)
                baseRingStart = vi;
                for (int k = 0; k < ringVerts; ++k) {
                    int idx = k % Slices;
                    Vector3d radial = cosTable[idx] * u + sinTable[idx] * v;
                    Vector3d sn = nRadial * radial + nAxial * w;
                    vertices[vi] = baseOrigin + rBase * radial;
                    normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                    uv[vi] = new Vector2f((float)k / Slices, 0.0f);
                    vi++;
                }

                int apexStart = vi;
                if (NoSharedVertices) {
                    for (int k = 0; k < Slices; ++k) {
                        double midAngle = (k + 0.5) * dTheta;
                        Vector3d radial = Math.Cos(midAngle) * u + Math.Sin(midAngle) * v;
                        Vector3d sn = nRadial * radial + nAxial * w;
                        vertices[vi] = topOrigin;
                        normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                        uv[vi] = new Vector2f((k + 0.5f) / Slices, 1.0f);
                        vi++;
                    }
                } else {
                    vertices[vi] = topOrigin;
                    normals[vi] = new Vector3f((float)w.x, (float)w.y, (float)w.z).Normalized;
                    uv[vi] = new Vector2f(0.5f, 1.0f);
                    vi++;
                }

                for (int k = 0; k < Slices; ++k) {
                    int kNext = NoSharedVertices ? (k + 1) : ((k + 1) % Slices);
                    int b0 = baseRingStart + k;
                    int b1 = baseRingStart + kNext;
                    int apex = NoSharedVertices ? (apexStart + k) : apexStart;
                    groups[ti] = 1;
                    triangles.Set(ti++, b0, b1, apex, flip);
                }
            } else {
                // Bottom-pointed cone (BaseRadius == 0)
                topRingStart = vi;
                for (int k = 0; k < ringVerts; ++k) {
                    int idx = k % Slices;
                    Vector3d radial = cosTable[idx] * u + sinTable[idx] * v;
                    Vector3d sn = nRadial * radial + nAxial * w;
                    vertices[vi] = topOrigin + rTop * radial;
                    normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                    uv[vi] = new Vector2f((float)k / Slices, 1.0f);
                    vi++;
                }

                int apexStart = vi;
                if (NoSharedVertices) {
                    for (int k = 0; k < Slices; ++k) {
                        double midAngle = (k + 0.5) * dTheta;
                        Vector3d radial = Math.Cos(midAngle) * u + Math.Sin(midAngle) * v;
                        Vector3d sn = nRadial * radial + nAxial * w;
                        vertices[vi] = baseOrigin;
                        normals[vi] = new Vector3f((float)sn.x, (float)sn.y, (float)sn.z).Normalized;
                        uv[vi] = new Vector2f((k + 0.5f) / Slices, 0.0f);
                        vi++;
                    }
                } else {
                    vertices[vi] = baseOrigin;
                    normals[vi] = new Vector3f((float)-w.x, (float)-w.y, (float)-w.z).Normalized;
                    uv[vi] = new Vector2f(0.5f, 0.0f);
                    vi++;
                }

                for (int k = 0; k < Slices; ++k) {
                    int kNext = NoSharedVertices ? (k + 1) : ((k + 1) % Slices);
                    int t0 = topRingStart + k;
                    int t1 = topRingStart + kNext;
                    int apex = NoSharedVertices ? (apexStart + k) : apexStart;
                    groups[ti] = 1;
                    triangles.Set(ti++, apex, t1, t0, flip);
                }
            }

            Vector3f nBase = new Vector3f((float)-w.x, (float)-w.y, (float)-w.z).Normalized;
            Vector3f nTop = new Vector3f((float)w.x, (float)w.y, (float)w.z).Normalized;

            if (capBase) {
                int cBase = vi;
                vertices[vi] = baseOrigin;
                normals[vi] = nBase;
                uv[vi] = new Vector2f(0.5f, 0.5f);
                vi++;

                int capRing = baseRingStart;
                if (NoSharedVertices) {
                    capRing = vi;
                    for (int k = 0; k < Slices; ++k) {
                        Vector3d radial = cosTable[k] * u + sinTable[k] * v;
                        vertices[vi] = baseOrigin + rBase * radial;
                        normals[vi] = nBase;
                        uv[vi] = new Vector2f((float)(0.5 * (1.0 + cosTable[k])), (float)(0.5 * (1.0 + sinTable[k])));
                        vi++;
                    }
                }

                for (int k = 0; k < Slices; ++k) {
                    int kNext = (k + 1) % Slices;
                    groups[ti] = 2;
                    triangles.Set(ti++, cBase, capRing + kNext, capRing + k, flip);
                }
            }

            if (capTop) {
                int cTop = vi;
                vertices[vi] = topOrigin;
                normals[vi] = nTop;
                uv[vi] = new Vector2f(0.5f, 0.5f);
                vi++;

                int capRing = topRingStart;
                if (NoSharedVertices) {
                    capRing = vi;
                    for (int k = 0; k < Slices; ++k) {
                        Vector3d radial = cosTable[k] * u + sinTable[k] * v;
                        vertices[vi] = topOrigin + rTop * radial;
                        normals[vi] = nTop;
                        uv[vi] = new Vector2f((float)(0.5 * (1.0 + cosTable[k])), (float)(0.5 * (1.0 + sinTable[k])));
                        vi++;
                    }
                }

                for (int k = 0; k < Slices; ++k) {
                    int kNext = (k + 1) % Slices;
                    groups[ti] = 3;
                    triangles.Set(ti++, cTop, capRing + k, capRing + kNext, flip);
                }
            }

            return this;
        }

        static void BuildBasis(Vector3d w, Vector3d referenceDir, out Vector3d u, out Vector3d v)
        {
            if (TrySafeNormalize(referenceDir, out Vector3d refUnit)) {
                Vector3d proj = refUnit - refUnit.Dot(w) * w;
                if (proj.LengthSquared > 1e-24 && TrySafeNormalize(proj, out u)) {
                    v = w.Cross(u);
                    if (TrySafeNormalize(v, out v))
                        return;
                }
            }

            Vector3d pick = (Math.Abs(w.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d ortho = pick - pick.Dot(w) * w;
            TrySafeNormalize(ortho, out u);
            v = w.Cross(u);
            TrySafeNormalize(v, out v);
        }

        static bool TrySafeNormalize(Vector3d vec, out Vector3d unit)
        {
            double maxC = Math.Max(Math.Abs(vec.x), Math.Max(Math.Abs(vec.y), Math.Abs(vec.z)));
            if (maxC == 0.0 || !MathUtil.IsFinite(maxC)) {
                unit = Vector3d.Zero;
                return false;
            }
            // Fast path for already-unit axis vectors (preserves exact coordinate axes without rounding).
            double lenSq = vec.LengthSquared;
            if (lenSq == 1.0) {
                unit = vec;
                return true;
            }
            // Scale by an exact power of two so very small or very large vectors never underflow/overflow.
            long bits = BitConverter.DoubleToInt64Bits(maxC);
            int biased = (int)((bits >> 52) & 0x7FFL);
            int exp;
            if (biased == 0) {
                double norm = maxC * 18014398509481984.0;
                exp = (int)((BitConverter.DoubleToInt64Bits(norm) >> 52) & 0x7FFL) - 1023 - 54;
            } else {
                exp = biased - 1023;
            }
            Vector3d scaled = new Vector3d(
                ScaleByPow2(vec.x, -exp),
                ScaleByPow2(vec.y, -exp),
                ScaleByPow2(vec.z, -exp));
            double len = scaled.Length;
            unit = scaled / len;
            return true;
        }

        static double ScaleByPow2(double v, int exp)
        {
            if (v == 0.0 || exp == 0)
                return v;
            while (exp > 1023) {
                v *= BitConverter.Int64BitsToDouble((long)(1023 + 1023) << 52);
                exp -= 1023;
            }
            while (exp < -1022) {
                v *= BitConverter.Int64BitsToDouble((long)(-1022 + 1023) << 52);
                exp += 1022;
            }
            return v * BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }
    }
}
