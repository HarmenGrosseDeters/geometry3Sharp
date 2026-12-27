#nullable enable
using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Kind of 3MF property group stored in <see cref="ThreeMFPropertyGroup"/>.
    /// </summary>
    public enum ThreeMFPropertyGroupKind
    {
        /// <summary>Core <c>basematerials</c> resource (<c>base</c> entries with name and displaycolor).</summary>
        BaseMaterials = 0,
        /// <summary>Materials extension <c>m:colorgroup</c> resource (<c>m:color</c> entries).</summary>
        ColorGroup = 1
    }

    /// <summary>
    /// A single material entry inside a 3MF <c>basematerials</c> group.
    /// </summary>
    public sealed class ThreeMFBaseMaterial
    {
        /// <summary>Material display name (may be empty if omitted in input XML).</summary>
        public string Name { get; set; }
        /// <summary>Display color parsed from <c>#RRGGBB</c> or <c>#RRGGBBAA</c>.</summary>
        public Colorb DisplayColor { get; set; }

        /// <summary>Create a base material entry with the given name and display color.</summary>
        public ThreeMFBaseMaterial(string name, Colorb displayColor)
        {
            Name = name ?? string.Empty;
            DisplayColor = displayColor;
        }
    }

    /// <summary>
    /// A 3MF property group resource (<c>basematerials</c> or <c>m:colorgroup</c>) identified by a positive integer ID.
    /// </summary>
    public sealed class ThreeMFPropertyGroup
    {
        /// <summary>Positive 3MF resource ID.</summary>
        public int Id { get; }
        /// <summary>Resource kind (<see cref="ThreeMFPropertyGroupKind.BaseMaterials"/> or <see cref="ThreeMFPropertyGroupKind.ColorGroup"/>).</summary>
        public ThreeMFPropertyGroupKind Kind { get; }
        /// <summary>Base material entries (populated when <see cref="Kind"/> is <see cref="ThreeMFPropertyGroupKind.BaseMaterials"/>).</summary>
        public List<ThreeMFBaseMaterial> BaseMaterials { get; }
        /// <summary>Color entries (populated when <see cref="Kind"/> is <see cref="ThreeMFPropertyGroupKind.ColorGroup"/>).</summary>
        public List<Colorb> Colors { get; }

        /// <summary>Number of entries in this property group.</summary>
        public int Count {
            get {
                return Kind == ThreeMFPropertyGroupKind.BaseMaterials ? BaseMaterials.Count : Colors.Count;
            }
        }

        /// <summary>Create an empty property group of the given ID and kind.</summary>
        public ThreeMFPropertyGroup(int id, ThreeMFPropertyGroupKind kind)
        {
            Id = id;
            Kind = kind;
            BaseMaterials = new List<ThreeMFBaseMaterial>();
            Colors = new List<Colorb>();
        }

        /// <summary>Create a <c>basematerials</c> property group initialized with <paramref name="materials"/>.</summary>
        public static ThreeMFPropertyGroup CreateBaseMaterials(int id, IEnumerable<ThreeMFBaseMaterial> materials)
        {
            if (materials == null)
                throw new ArgumentNullException(nameof(materials));
            ThreeMFPropertyGroup group = new ThreeMFPropertyGroup(id, ThreeMFPropertyGroupKind.BaseMaterials);
            foreach (ThreeMFBaseMaterial m in materials) {
                if (m == null)
                    throw new ArgumentException("Base material entry cannot be null", nameof(materials));
                group.BaseMaterials.Add(new ThreeMFBaseMaterial(m.Name, m.DisplayColor));
            }
            return group;
        }

        /// <summary>Create an <c>m:colorgroup</c> property group initialized with <paramref name="colors"/>.</summary>
        public static ThreeMFPropertyGroup CreateColorGroup(int id, IEnumerable<Colorb> colors)
        {
            if (colors == null)
                throw new ArgumentNullException(nameof(colors));
            ThreeMFPropertyGroup group = new ThreeMFPropertyGroup(id, ThreeMFPropertyGroupKind.ColorGroup);
            group.Colors.AddRange(colors);
            return group;
        }

        /// <summary>Return the RGBA color at <paramref name="index"/> within this group.</summary>
        public Colorb GetColor(int index)
        {
            return Kind == ThreeMFPropertyGroupKind.BaseMaterials
                ? BaseMaterials[index].DisplayColor
                : Colors[index];
        }
    }

    /// <summary>
    /// Resolved 3MF property reference (<c>pid</c>, <c>p1</c>, <c>p2</c>, <c>p3</c>) for a single triangle.
    /// </summary>
    public readonly struct ThreeMFTriangleProperty : IEquatable<ThreeMFTriangleProperty>
    {
        /// <summary>Property group resource ID (0 when no property is assigned).</summary>
        public readonly int PropertyGroupId;
        /// <summary>Property index for triangle vertex 1 (-1 when unassigned).</summary>
        public readonly int P1;
        /// <summary>Property index for triangle vertex 2 (-1 when unassigned).</summary>
        public readonly int P2;
        /// <summary>Property index for triangle vertex 3 (-1 when unassigned).</summary>
        public readonly int P3;

        /// <summary>Sentinel value representing a triangle with no assigned material or color property.</summary>
        public static readonly ThreeMFTriangleProperty None = new ThreeMFTriangleProperty(0, -1, -1, -1);

        /// <summary>True when this triangle carries a resolved property group and index.</summary>
        public bool HasProperty { get { return PropertyGroupId > 0 && P1 >= 0; } }

        /// <summary>Create a uniform triangle property referencing <paramref name="p1"/> for all three corners.</summary>
        public ThreeMFTriangleProperty(int propertyGroupId, int p1)
            : this(propertyGroupId, p1, p1, p1)
        {
        }

        /// <summary>Create a per-corner triangle property referencing <paramref name="p1"/>, <paramref name="p2"/>, <paramref name="p3"/>.</summary>
        public ThreeMFTriangleProperty(int propertyGroupId, int p1, int p2, int p3)
        {
            PropertyGroupId = propertyGroupId;
            P1 = p1;
            P2 = p2;
            P3 = p3;
        }

        /// <inheritdoc />
        public bool Equals(ThreeMFTriangleProperty other)
        {
            return PropertyGroupId == other.PropertyGroupId
                && P1 == other.P1
                && P2 == other.P2
                && P3 == other.P3;
        }

        /// <inheritdoc />
        public override bool Equals(object? obj)
        {
            return obj is ThreeMFTriangleProperty other && Equals(other);
        }

        /// <inheritdoc />
        public override int GetHashCode()
        {
            unchecked {
                int h = 17;
                h = h * 31 + PropertyGroupId;
                h = h * 31 + P1;
                h = h * 31 + P2;
                h = h * 31 + P3;
                return h;
            }
        }

        /// <summary>Equality operator.</summary>
        public static bool operator ==(ThreeMFTriangleProperty left, ThreeMFTriangleProperty right) { return left.Equals(right); }

        /// <summary>Inequality operator.</summary>
        public static bool operator !=(ThreeMFTriangleProperty left, ThreeMFTriangleProperty right) { return !left.Equals(right); }

        /// <inheritdoc />
        public override string ToString()
        {
            if (!HasProperty)
                return "None";
            return "pid=" + PropertyGroupId + "(" + P1 + "," + P2 + "," + P3 + ")";
        }
    }

    /// <summary>
    /// A 3MF triangle set (<c>t:triangleset</c>) mapping a named set and identifier to triangle indices
    /// (and, when read into a <see cref="DMesh3"/>, the assigned triangle group ID).
    /// </summary>
    public sealed class ThreeMFTriangleSet
    {
        /// <summary>Human-readable set name (<c>name</c> attribute).</summary>
        public string Name { get; set; }
        /// <summary>Stable identifier (<c>identifier</c> attribute).</summary>
        public string Identifier { get; set; }
        /// <summary>Assigned 1-based <see cref="DMesh3"/> triangle group ID (0 if unassigned).</summary>
        public int GroupId { get; set; }
        /// <summary>Zero-based triangle indices (on write: in <c>Mesh.TriangleIndices()</c> order; on read: built mesh triangle IDs/indices).</summary>
        public List<int> TriangleIndices { get; }

        /// <summary>Create a triangle set with the given name, identifier, and optional group ID.</summary>
        public ThreeMFTriangleSet(string name, string identifier, int groupId = 0)
        {
            Name = name ?? string.Empty;
            Identifier = identifier ?? string.Empty;
            GroupId = groupId;
            TriangleIndices = new List<int>();
        }

        /// <summary>Create a triangle set populated with the given triangle indices.</summary>
        public ThreeMFTriangleSet(string name, string identifier, IEnumerable<int> triangleIndices, int groupId = 0)
            : this(name, identifier, groupId)
        {
            if (triangleIndices == null)
                throw new ArgumentNullException(nameof(triangleIndices));
            TriangleIndices.AddRange(triangleIndices);
        }
    }

    /// <summary>
    /// Extension metadata extracted for a single build item by <see cref="ThreeMFReader"/>.
    /// </summary>
    public sealed class ThreeMFMeshExtensions
    {
        /// <summary>Name attribute of the build-item root object, if any.</summary>
        public string? ObjectName { get; set; }
        /// <summary>Resolved root-object <c>pid</c> attribute (remapped if a secondary model part reused an ID), if any.</summary>
        public int? ObjectPropertyGroupId { get; set; }
        /// <summary>Root-object <c>pindex</c> attribute, if any.</summary>
        public int? ObjectPropertyIndex { get; set; }
        /// <summary>Per-triangle resolved property references, aligned with emitted valid triangle order.</summary>
        public List<ThreeMFTriangleProperty> TriangleProperties { get; } = new List<ThreeMFTriangleProperty>();
        /// <summary>Per-triangle representative RGBA colors (from <c>p1</c>; null when unassigned), aligned with emitted valid triangle order.</summary>
        public List<Colorb?> TriangleColors { get; } = new List<Colorb?>();
        /// <summary>Triangle sets belonging to this build item (with indices mapped to emitted mesh triangle IDs/indices).</summary>
        public List<ThreeMFTriangleSet> TriangleSets { get; } = new List<ThreeMFTriangleSet>();
        /// <summary>Beam lattices contained in this build item (transformed into the reader's output coordinates/units).</summary>
        public List<BeamLattice3> BeamLattices { get; } = new List<BeamLattice3>();
        /// <summary>First beam lattice in <see cref="BeamLattices"/>, or null if this build item contains none.</summary>
        public BeamLattice3? BeamLattice {
            get { return BeamLattices.Count > 0 ? BeamLattices[0] : null; }
        }

        /// <summary>
        /// Look up all three corner RGBA colors (<c>p1</c>, <c>p2</c>, <c>p3</c>) for emitted triangle
        /// <paramref name="triangleIndex"/> using <paramref name="data"/>.
        /// Returns false if the triangle has no property or its group cannot be resolved.
        /// </summary>
        public bool TryGetTriangleCornerColors(
            int triangleIndex,
            ThreeMFExtensionData data,
            out Colorb c1,
            out Colorb c2,
            out Colorb c3)
        {
            c1 = c2 = c3 = new Colorb(0, 0, 0, 0);
            if (data == null || triangleIndex < 0 || triangleIndex >= TriangleProperties.Count)
                return false;
            ThreeMFTriangleProperty prop = TriangleProperties[triangleIndex];
            if (!prop.HasProperty)
                return false;
            if (!data.PropertyGroups.TryGetValue(prop.PropertyGroupId, out ThreeMFPropertyGroup? group) || group == null)
                return false;
            if (prop.P2 < -1 || prop.P3 < -1)
                return false;
            int p2 = prop.P2 == -1 ? prop.P1 : prop.P2;
            int p3 = prop.P3 == -1 ? prop.P1 : prop.P3;
            if (prop.P1 < 0 || prop.P1 >= group.Count || p2 < 0 || p2 >= group.Count || p3 < 0 || p3 >= group.Count)
                return false;
            c1 = group.GetColor(prop.P1);
            c2 = group.GetColor(p2);
            c3 = group.GetColor(p3);
            return true;
        }
    }

    /// <summary>
    /// Extension data collected by <see cref="ThreeMFReader.Read"/> across all read model parts and build items.
    /// </summary>
    public sealed class ThreeMFExtensionData
    {
        /// <summary>
        /// All <c>basematerials</c> and <c>m:colorgroup</c> resources keyed by resource ID in ascending order.
        /// Colliding IDs from secondary production-extension model parts are remapped to fresh positive IDs.
        /// </summary>
        public SortedDictionary<int, ThreeMFPropertyGroup> PropertyGroups { get; } = new SortedDictionary<int, ThreeMFPropertyGroup>();

        /// <summary>Per-build-item extension metadata, aligned 1:1 with the meshes appended to the builder.</summary>
        public List<ThreeMFMeshExtensions> Meshes { get; } = new List<ThreeMFMeshExtensions>();

        /// <summary>Flat list of all transformed beam lattices across all build items, in build order.</summary>
        public List<BeamLattice3> BeamLattices { get; } = new List<BeamLattice3>();

        /// <summary>Clear all collected extension data (called at the start of every <see cref="ThreeMFReader.Read"/>).</summary>
        public void Clear()
        {
            PropertyGroups.Clear();
            Meshes.Clear();
            BeamLattices.Clear();
        }
    }

    /// <summary>
    /// Opt-in per-mesh extension payloads passed to <see cref="ThreeMFWriter"/> via <see cref="ThreeMFWriteExtensions"/>.
    /// </summary>
    public sealed class ThreeMFMeshWriteExtensions
    {
        /// <summary>Optional object-level <c>pid</c> referencing a group in <see cref="ThreeMFWriteExtensions.PropertyGroups"/>.</summary>
        public int? ObjectPropertyGroupId { get; set; }
        /// <summary>Optional object-level <c>pindex</c> within <see cref="ObjectPropertyGroupId"/>.</summary>
        public int? ObjectPropertyIndex { get; set; }
        /// <summary>
        /// Optional per-triangle property references aligned with <c>Mesh.TriangleIndices()</c> order.
        /// Length must match <c>Mesh.TriangleCount</c>.
        /// </summary>
        public IReadOnlyList<ThreeMFTriangleProperty>? TriangleProperties { get; set; }
        /// <summary>
        /// When true and the mesh has triangle groups (<c>IMesh.HasTriangleGroups</c>), emit <c>t:trianglesets</c>
        /// with one set per distinct group ID (in ascending order). Emits sorted, deduplicated <c>t:ref</c> elements
        /// by default; set <see cref="ThreeMFWriteExtensions.WriteTriangleSetRanges"/> to true to collapse contiguous
        /// runs into <c>t:refrange</c>.
        /// </summary>
        public bool WriteTriangleSetsFromGroups { get; set; }
        /// <summary>Optional callback mapping a triangle group ID to <c>t:triangleset/@name</c>.</summary>
        public Func<int, string>? TriangleSetNameFunc { get; set; }
        /// <summary>Optional callback mapping a triangle group ID to <c>t:triangleset/@identifier</c>.</summary>
        public Func<int, string>? TriangleSetIdentifierFunc { get; set; }
        /// <summary>Optional explicit triangle sets (takes precedence over <see cref="WriteTriangleSetsFromGroups"/>, including when empty).</summary>
        public IReadOnlyList<ThreeMFTriangleSet>? TriangleSets { get; set; }
        /// <summary>
        /// Optional beam lattice (<c>b:beamlattice</c>) written inside this object's <c>mesh</c>.
        /// If the <see cref="WriteMesh.Mesh"/> also has vertices/triangles, lattice nodes are appended after mesh vertices
        /// with their beam indices shifted automatically.
        /// </summary>
        public BeamLattice3? BeamLattice { get; set; }
    }

    /// <summary>
    /// Opt-in 3MF manufacturing extension payloads passed to <see cref="ThreeMFWriter"/>.
    /// Leaving this null keeps <see cref="ThreeMFWriter"/> output byte-identical to core-only output.
    /// </summary>
    public sealed class ThreeMFWriteExtensions
    {
        /// <summary>
        /// Property groups (<c>basematerials</c> and <c>m:colorgroup</c>) written before objects in ascending ID order.
        /// </summary>
        public SortedDictionary<int, ThreeMFPropertyGroup> PropertyGroups { get; } = new SortedDictionary<int, ThreeMFPropertyGroup>();

        /// <summary>Optional per-mesh extension entries matching the count and order of <c>vMeshes</c>.</summary>
        public List<ThreeMFMeshWriteExtensions?>? MeshExtensions { get; set; }

        /// <summary>
        /// Convenience switch: when true, emit <c>t:trianglesets</c> for every mesh with <c>HasTriangleGroups</c>
        /// that does not supply explicit <see cref="ThreeMFMeshWriteExtensions.TriangleSets"/>.
        /// </summary>
        public bool WriteTriangleSetsFromGroups { get; set; }

        /// <summary>
        /// When false (default), <c>t:trianglesets</c> emits sorted, deduplicated <c>t:ref</c> elements so
        /// <c>lib3mf 2.5.0</c> strict mode loads them with zero warnings. When true, contiguous runs are collapsed
        /// into <c>t:refrange</c> elements (3MF Core Specification 1.3/1.4 section 5.3).
        /// </summary>
        public bool WriteTriangleSetRanges { get; set; }

        /// <summary>Optional default callback mapping a triangle group ID to <c>t:triangleset/@name</c>.</summary>
        public Func<int, string>? TriangleSetNameFunc { get; set; }

        /// <summary>Optional default callback mapping a triangle group ID to <c>t:triangleset/@identifier</c>.</summary>
        public Func<int, string>? TriangleSetIdentifierFunc { get; set; }
    }

    /// <summary>
    /// Shared namespace constants, strict hex color and cap-mode parsers/formatters, and
    /// bounded-stream helpers for 3MF manufacturing extensions.
    /// </summary>
    public static class ThreeMFExtensions
    {
        /// <summary>XML namespace of the 3MF Core Specification.</summary>
        public const string CoreNamespace = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
        /// <summary>XML namespace of the 3MF Materials and Properties Extension.</summary>
        public const string MaterialNamespace = "http://schemas.microsoft.com/3dmanufacturing/material/2015/02";
        /// <summary>XML namespace of the 3MF Triangle Sets Extension.</summary>
        public const string TriangleSetsNamespace = "http://schemas.microsoft.com/3dmanufacturing/trianglesets/2021/07";
        /// <summary>XML namespace of the 3MF Beam Lattice Extension.</summary>
        public const string BeamLatticeNamespace = "http://schemas.microsoft.com/3dmanufacturing/beamlattice/2017/02";

        static readonly char[] HexUpper = "0123456789ABCDEF".ToCharArray();

        /// <summary>
        /// Strictly parse a 3MF sRGB hex color in <c>#RRGGBB</c> or <c>#RRGGBBAA</c> form (ASCII hex digits, no whitespace).
        /// Alpha defaults to 255 for 6-digit colors. Returns false for any malformed input.
        /// </summary>
        public static bool TryParseColor(string? text, out Colorb color)
        {
            color = new Colorb(0, 0, 0, 0);
            if (text == null || (text.Length != 7 && text.Length != 9) || text[0] != '#')
                return false;

            int r, g, b, a = 255;
            if (!TryParseHexByte(text, 1, out r)
                || !TryParseHexByte(text, 3, out g)
                || !TryParseHexByte(text, 5, out b))
                return false;
            if (text.Length == 9 && !TryParseHexByte(text, 7, out a))
                return false;

            color = new Colorb((byte)r, (byte)g, (byte)b, (byte)a);
            return true;
        }

        /// <summary>
        /// Format an RGBA <see cref="Colorb"/> as uppercase <c>#RRGGBB</c> (when <c>a == 255</c>)
        /// or <c>#RRGGBBAA</c> (when <c>a &lt; 255</c>).
        /// </summary>
        public static string FormatColor(Colorb color)
        {
            if (color.a == 255) {
                char[] buf = new char[7];
                buf[0] = '#';
                WriteHexByte(buf, 1, color.r);
                WriteHexByte(buf, 3, color.g);
                WriteHexByte(buf, 5, color.b);
                return new string(buf);
            }
            char[] bufA = new char[9];
            bufA[0] = '#';
            WriteHexByte(bufA, 1, color.r);
            WriteHexByte(bufA, 3, color.g);
            WriteHexByte(bufA, 5, color.b);
            WriteHexByte(bufA, 7, color.a);
            return new string(bufA);
        }

        /// <summary>
        /// Parse a 3MF beam-lattice cap attribute (<c>"hemisphere"</c>, <c>"sphere"</c>, or <c>"butt"</c>).
        /// </summary>
        public static bool TryParseCapMode(string? text, out BeamLatticeCapMode mode)
        {
            mode = BeamLatticeCapMode.Sphere;
            if (text == null)
                return false;
            switch (text) {
                case "hemisphere":
                    mode = BeamLatticeCapMode.Hemisphere;
                    return true;
                case "sphere":
                    mode = BeamLatticeCapMode.Sphere;
                    return true;
                case "butt":
                    mode = BeamLatticeCapMode.Butt;
                    return true;
                default:
                    return false;
            }
        }

        /// <summary>Format a <see cref="BeamLatticeCapMode"/> as its 3MF XML attribute value.</summary>
        public static string FormatCapMode(BeamLatticeCapMode mode)
        {
            switch (mode) {
                case BeamLatticeCapMode.Hemisphere: return "hemisphere";
                case BeamLatticeCapMode.Sphere: return "sphere";
                case BeamLatticeCapMode.Butt: return "butt";
                default: throw new ArgumentOutOfRangeException(nameof(mode), "Invalid BeamLatticeCapMode value: " + mode);
            }
        }

        static bool TryParseHexByte(string s, int index, out int value)
        {
            int hi = HexDigit(s[index]);
            int lo = HexDigit(s[index + 1]);
            if (hi < 0 || lo < 0) {
                value = 0;
                return false;
            }
            value = (hi << 4) | lo;
            return true;
        }

        static int HexDigit(char c)
        {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'A' && c <= 'F') return c - 'A' + 10;
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            return -1;
        }

        static void WriteHexByte(char[] buf, int index, byte b)
        {
            buf[index] = HexUpper[(b >> 4) & 0xF];
            buf[index + 1] = HexUpper[b & 0xF];
        }

        // Accumulates decompressed bytes read across all ZIP entries of one 3MF package; MaxBytes <= 0 disables the cap.
        internal sealed class ByteCounter
        {
            public long ReadBytes;
            public readonly long MaxBytes;

            public ByteCounter(long maxBytes)
            {
                MaxBytes = maxBytes;
            }

            public void Add(int count)
            {
                if (MaxBytes > 0 && count > MaxBytes - ReadBytes)
                    throw new InvalidDataException("3MF decompressed content exceeds MaxDecompressedBytes (" + MaxBytes + ")");
                ReadBytes += count;
            }
        }

        internal sealed class ByteLimitStream : Stream
        {
            readonly Stream inner;
            readonly ByteCounter counter;
            readonly CancellationToken cancel;

            public ByteLimitStream(Stream inner, ByteCounter counter, CancellationToken cancel = default(CancellationToken))
            {
                this.inner = inner;
                this.counter = counter;
                this.cancel = cancel;
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (cancel.IsCancellationRequested)
                    throw new OperationCanceledException("3MF read cancelled", cancel);
                if (count <= 0)
                    return 0;
                int toRead = count;
                if (counter.MaxBytes > 0) {
                    long remaining = counter.MaxBytes - counter.ReadBytes;
                    if (remaining < 0)
                        throw new InvalidDataException("3MF decompressed content exceeds MaxDecompressedBytes (" + counter.MaxBytes + ")");
                    // Read at most one byte past remaining so oversized entries fail immediately without buffering excess data.
                    toRead = remaining < int.MaxValue ? (int)Math.Min(count, remaining + 1) : count;
                }
                int n = inner.Read(buffer, offset, toRead);
                if (n > 0)
                    counter.Add(n);
                return n;
            }

            protected override void Dispose(bool disposing)
            {
                if (disposing)
                    inner.Dispose();
                base.Dispose(disposing);
            }

            public override bool CanRead { get { return true; } }
            public override bool CanSeek { get { return false; } }
            public override bool CanWrite { get { return false; } }
            public override long Length { get { throw new NotSupportedException(); } }
            public override long Position { get { throw new NotSupportedException(); } set { throw new NotSupportedException(); } }
            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) { throw new NotSupportedException(); }
            public override void SetLength(long value) { throw new NotSupportedException(); }
            public override void Write(byte[] buffer, int offset, int count) { throw new NotSupportedException(); }
        }
    }
}
