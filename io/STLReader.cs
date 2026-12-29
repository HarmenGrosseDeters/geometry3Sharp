using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Runtime.InteropServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Read ASCII/Binary STL file and produce set of meshes.
    /// 
    /// Since STL is just a list of disconnected triangles, by default we try to
    /// merge vertices together. Use .RebuildStrategy to disable this and/or configure
    /// which algorithm is used. If you are using via StandardMeshReader, you can add
    /// .StrategyFlag to ReadOptions.CustomFlags.Integers (value is a Strategy) to set this.
    /// 
    /// Each ascii "solid" becomes one mesh; binary STL is always one mesh. Facet normals are ignored.
    /// Vertices of binary STL are float by the format; vertices of ascii STL are read as double (correctly rounded, invariant
    /// culture), and the welding strategies compare them in double, so a file written with more digits than a float holds
    /// (eg STLWriter's RealPrecisionDigits at large coordinates) keeps them (#1803; before, ascii was read as float too).
    /// What changed with that for ascii files: a coordinate beyond the float range (eg 1e39) is finite now (before: infinity,
    /// refused unless ReadOptions.AllowNonFiniteCoordinates), one below it (eg 1e-46) is no longer 0, and two copies of a
    /// vertex that were written with different digits but round to the same float are two points now (welded only by the
    /// tolerant weld, within WeldTolerance). STLSolid.Vertices still holds the float copy for subclasses; if a subclass
    /// changes it, the build uses the floats. The ascii vertices are held in float and in double until the next Read.
    /// STL has no units. A truncated binary file is read up to the last complete
    /// triangle without error; an ascii file without solids reads Ok with no meshes.
    /// Use the BinaryReader overload for binary STL and the TextReader overload for ascii
    /// (<see cref="STLFormatReader"/> detects which one to use).
    /// 
    /// TODO: document welding strategies. There is no "best" one, they all fail
    /// in some cases, because STL is a stupid and horrible format.
    /// 
    /// STL Binary supports a per-triangle short-int that is usually used to specify color.
    /// However since we do not support per-triangle color in DMesh3, this color
    /// cannot be directly used. Instead of hardcoding behavior, we return the list of shorts
    /// if requested via IMeshBuilder Metadata. Set .WantPerTriAttribs=true or attach flag .PerTriAttribFlag
    /// (in ReadOptions.CustomFlags.Flags). After the read finishes you can get the face color list via:
    ///    DVector&lt;short&gt; colors = Builder.Metadata[0][STLReader.PerTriAttribMetadataName] as DVector&lt;short&gt;;
    /// (for DMesh3Builder, which is the only builder that supports Metadata)
    /// </summary>
    public class STLReader : IMeshReader
    {

        /// <summary>
        /// How vertices of the STL triangle soup are merged into a connected mesh
        /// </summary>
        public enum Strategy
        {
            NoProcessing = 0,           // return triangle soup
            IdenticalVertexWeld = 1,    // merge identical vertices. Logically sensible but doesn't always work on ASCII STL.
            TolerantVertexWeld = 2,     // merge vertices within .WeldTolerance

            AutoBestResult = 3          // try identical weld first, if there are holes then try tolerant weld, and return "best" result
                                        // ("best" is not well-defined...)
        }

        /// <summary>
        /// Which algorithm is used to try to reconstruct mesh topology from STL triangle soup
        /// </summary>
        public Strategy RebuildStrategy = Strategy.AutoBestResult;

        /// <summary>
        /// Vertices within this distance are considered "the same" by welding strategies.
        /// Left at its default (1e-6), AutoBestResult does not let it collapse triangles of a small mesh: where the weld
        /// would, it welds with 1e-6 of the largest box side instead (#3721).
        /// </summary>
        public double WeldTolerance = MathUtil.ZeroTolerancef;


        /// <summary>
        /// Binary STL supports per-triangle integer attribute, which is often used
        /// to store face colors. If this flag is true, we will attach these face
        /// colors to the returned mesh via IMeshBuilder.AppendMetaData
        /// </summary>
        public bool WantPerTriAttribs = false;

        /// <summary>
        /// name argument passed to IMeshBuilder.AppendMetaData
        /// </summary>
        public static string PerTriAttribMetadataName = "tri_attrib";


        /// <summary> connect to this event to get warning messages </summary>
		public event ParsingMessagesHandler warningEvent;


        //int nWarningLevel = 0;      // 0 == no diagnostics, 1 == basic, 2 == crazy
        Dictionary<string, int> warningCount = new Dictionary<string, int>();



        /// <summary> ReadOptions.CustomFlags flag for configuring .RebuildStrategy </summary>
        public const string StrategyFlag = "-stl-weld-strategy";

        /// <summary> ReadOptions.CustomFlags flag for configuring .WantPerTriAttribs </summary>
        public const string PerTriAttribFlag = "-want-tri-attrib";


        void ParseArguments(CommandArgumentSet args)
        {
            if ( args.Integers.ContainsKey(StrategyFlag) ) {
                RebuildStrategy = (Strategy)args.Integers[StrategyFlag];
            }
            if (args.Flags.ContainsKey(PerTriAttribFlag)) {
                WantPerTriAttribs = true;
            }
        }




        protected class STLSolid
        {
            public string Name;
            public DVectorArray3f Vertices = new DVectorArray3f();
            public DVector<short> TriAttribs = null;
        }


        List<STLSolid> Objects;

        // the vertices of the ascii solids in double (#1803), next to their float copy in STLSolid.Vertices (kept as before
        // for subclasses that read it); a solid without an entry (binary, or one made by a subclass) is built from the floats
        Dictionary<STLSolid, DVectorArray3d> doubleVertices = new Dictionary<STLSolid, DVectorArray3d>();

        void append_vertex(float x, float y, float z)
        {
            Objects.Last().Vertices.Append(x, y, z);
        }

        void append_vertex(double x, double y, double z)
        {
            STLSolid solid = Objects.Last();
            solid.Vertices.Append((float)x, (float)y, (float)z);
            DVectorArray3d d;
            if (doubleVertices.TryGetValue(solid, out d) == false) {
                d = new DVectorArray3d();
                doubleVertices[solid] = d;
            }
            d.Append(x, y, z);
        }

        // the double vertices of solid, or null: none (binary, or a solid made by a subclass), or the float copy no longer
        // matches them (a subclass changed solid.Vertices before building: its floats are used, as before #1803)
        DVectorArray3d double_vertices(STLSolid solid)
        {
            DVectorArray3d d;
            if (solid == null || doubleVertices.TryGetValue(solid, out d) == false || d.Count != solid.Vertices.Count)
                return null;
            DVectorArray3f f = solid.Vertices;
            for (int i = 0; i < d.Count; ++i) {
                Vector3d v = d[i];
                Vector3f w = f[i];
                if (((float)v.x).Equals(w.x) == false || ((float)v.y).Equals(w.y) == false || ((float)v.z).Equals(w.z) == false)
                    return null;
            }
            return d;
        }



        static float ReadSingleLittleEndian(byte[] buf, int offset)
        {
#if NET8_0_OR_GREATER
            return BitConverter.Int32BitsToSingle(
                System.Buffers.Binary.BinaryPrimitives.ReadInt32LittleEndian(buf.AsSpan(offset, 4)));
#else
            if (BitConverter.IsLittleEndian)
                return BitConverter.ToSingle(buf, offset);
            byte[] tmp = { buf[offset + 3], buf[offset + 2], buf[offset + 1], buf[offset] };
            return BitConverter.ToSingle(tmp, 0);
#endif
        }

        static short ReadInt16LittleEndian(byte[] buf, int offset)
        {
#if NET8_0_OR_GREATER
            return System.Buffers.Binary.BinaryPrimitives.ReadInt16LittleEndian(buf.AsSpan(offset, 2));
#else
            if (BitConverter.IsLittleEndian)
                return BitConverter.ToInt16(buf, offset);
            return (short)(buf[offset] | (buf[offset + 1] << 8));
#endif
        }


        sealed class STLLimitException : Exception
        {
            public STLLimitException(string message) : base(message) { }
        }

        MeshReadLimits activeLimits;
        long nAppendedVertices, nAppendedTriangles;

        void check_cancel()
        {
            if (activeLimits != null && activeLimits.Cancel.IsCancellationRequested) {
                activeLimits.Cancelled = true;
                throw new OperationCanceledException(activeLimits.Cancel);
            }
        }

        void check_vertex_cap(long currentPlusOne)
        {
            if (activeLimits != null && activeLimits.HasVerticesLimit && currentPlusOne > activeLimits.EffectiveVerticesCap - nAppendedVertices) {
                activeLimits.LimitExceeded = true;
                activeLimits.LimitMessage = string.Format(CultureInfo.InvariantCulture,
                    "STL vertex count exceeds MaxVertices ({0})", activeLimits.EffectiveVerticesCap);
                throw new STLLimitException(activeLimits.LimitMessage);
            }
        }

        void check_triangle_cap(long count)
        {
            if (activeLimits != null && activeLimits.HasTrianglesLimit && count > activeLimits.EffectiveTrianglesCap - nAppendedTriangles) {
                activeLimits.LimitExceeded = true;
                activeLimits.LimitMessage = string.Format(CultureInfo.InvariantCulture,
                    "STL triangle count exceeds MaxTriangles ({0})", activeLimits.EffectiveTrianglesCap);
                throw new STLLimitException(activeLimits.LimitMessage);
            }
        }

        void check_element_cap(long verts, long tris)
        {
            if (activeLimits != null && activeLimits.MaxElements > 0) {
                long used = nAppendedVertices + nAppendedTriangles;
                if (verts > activeLimits.MaxElements - used || tris > activeLimits.MaxElements - used - verts) {
                    activeLimits.LimitExceeded = true;
                    activeLimits.LimitMessage = string.Format(CultureInfo.InvariantCulture,
                        "STL element count exceeds MaxElements ({0})", activeLimits.MaxElements);
                    throw new STLLimitException(activeLimits.LimitMessage);
                }
            }
        }


        /// <summary>
        /// Read binary STL (80-byte header, triangle count, 50 bytes per triangle) into one mesh
        /// </summary>
        public IOReadResult Read(BinaryReader reader, ReadOptions options, IMeshBuilder builder)
        {
            activeLimits = options != null ? options.Limits : null;
            if (activeLimits != null)
                activeLimits.BeginRead();
            nAppendedVertices = 0;
            nAppendedTriangles = 0;
            try {
                if (options != null && options.CustomFlags != null)
                    ParseArguments(options.CustomFlags);

                if (activeLimits != null && activeLimits.Cancel.IsCancellationRequested)
                    return activeLimits.CancelRead();

                /*byte[] header = */reader.ReadBytes(80);
                int totalTris = reader.ReadInt32();
                if (activeLimits != null) {
                    uint uTotalTris = unchecked((uint)totalTris);
                    if (activeLimits.HasTrianglesLimit && uTotalTris > activeLimits.EffectiveTrianglesCap)
                        return activeLimits.Exceed("binary STL triangle count ({0}) exceeds MaxTriangles ({1})", uTotalTris, activeLimits.EffectiveTrianglesCap);
                    if (activeLimits.MaxElements > 0 && uTotalTris > activeLimits.MaxElements)
                        return activeLimits.Exceed("binary STL element count ({0}) exceeds MaxElements ({1})", uTotalTris, activeLimits.MaxElements);
                    if (RebuildStrategy == Strategy.NoProcessing && activeLimits.HasVerticesLimit && (long)uTotalTris > activeLimits.EffectiveVerticesCap / 3L)
                        return activeLimits.Exceed("binary STL vertex count ({0}) exceeds MaxVertices ({1})", (long)uTotalTris * 3L, activeLimits.EffectiveVerticesCap);
                }
                if (totalTris < 0)
                    return fail("binary STL declares a negative number of triangles (" + totalTris + ")");

                Objects = new List<STLSolid>();
                Objects.Add(new STLSolid());
                doubleVertices.Clear();

                DVector<short> tri_attribs = new DVector<short>();
                int nRead = 0;
                try {
                    Stream baseStream = reader.BaseStream;
                    long safeTris = totalTris;
                    if (baseStream.CanSeek) {
                        long maxFromStream = Math.Max(0L, (baseStream.Length - baseStream.Position) / 50L);
                        if (safeTris > maxFromStream)
                            safeTris = maxFromStream;
                    } else {
                        const long NonSeekableReserveCap = 4096L;
                        if (safeTris > NonSeekableReserveCap)
                            safeTris = NonSeekableReserveCap;
                    }
                    long maxTrisForBuffers = DVector<float>.MaxElementsFor(DVector<float>.ElementSizeBytes, DVector<float>.HasHardTwoGbLimit) / 9L;
                    if (safeTris > maxTrisForBuffers)
                        safeTris = maxTrisForBuffers;
                    if (safeTris > 0) {
                        Objects[0].Vertices.Reserve((int)(safeTris * 3L));
                        tri_attribs.Reserve((int)safeTris);
                    }

                    for (int i = 0; i < totalTris; ++i) {
                        if (activeLimits != null && (i & 255) == 0 && activeLimits.Cancel.IsCancellationRequested)
                            return activeLimits.CancelRead();
                        byte[] tri_bytes = reader.ReadBytes(50);
                        if (tri_bytes.Length < 50)
                            break;
                        nRead++;

                        // Binary STL triangle record: 12-byte normal (ignored), 36-byte vertices, 2-byte attribute
                        float ax = ReadSingleLittleEndian(tri_bytes, 12);
                        float ay = ReadSingleLittleEndian(tri_bytes, 16);
                        float az = ReadSingleLittleEndian(tri_bytes, 20);
                        float bx = ReadSingleLittleEndian(tri_bytes, 24);
                        float by = ReadSingleLittleEndian(tri_bytes, 28);
                        float bz = ReadSingleLittleEndian(tri_bytes, 32);
                        float cx = ReadSingleLittleEndian(tri_bytes, 36);
                        float cy = ReadSingleLittleEndian(tri_bytes, 40);
                        float cz = ReadSingleLittleEndian(tri_bytes, 44);
                        short attrib = ReadInt16LittleEndian(tri_bytes, 48);

                        if (ReadOptions.RejectsPosition(options, ax, ay, az))
                            return ReadOptions.NonFinitePosition(ax, ay, az);
                        if (ReadOptions.RejectsPosition(options, bx, by, bz))
                            return ReadOptions.NonFinitePosition(bx, by, bz);
                        if (ReadOptions.RejectsPosition(options, cx, cy, cz))
                            return ReadOptions.NonFinitePosition(cx, cy, cz);
                        append_vertex(ax, ay, az);
                        append_vertex(bx, by, bz);
                        append_vertex(cx, cy, cz);
                        tri_attribs.Add(attrib);
                    }

                } catch (Exception e) {
                    if (activeLimits != null) {
                        if (activeLimits.Cancelled || activeLimits.Cancel.IsCancellationRequested)
                            return activeLimits.CancelRead();
                        if (activeLimits.LimitExceeded)
                            return new IOReadResult(IOCode.FileParsingError, activeLimits.LimitMessage ?? e.Message);
                    }
                    return new IOReadResult(IOCode.GenericReaderError, "exception: " + e.Message);
                }

                // bytes after the declared triangles are ignored, with a warning (writers that fill the count in at the end leave
                // a zero there when they are interrupted)
                Stream stream = reader.BaseStream;
                long rest = (nRead == totalTris && stream.CanSeek) ? stream.Length - stream.Position : 0;
                if (rest > 0)
                    emit_warning("binary STL: " + rest + " bytes after the " + totalTris + " declared triangles are ignored");

                // (nothing has gone to the builder yet: a damaged file leaves no partial mesh)
                if (nRead < totalTris)
                    return fail("binary STL declares " + totalTris + " triangles but the file holds only " + nRead + " (the file is truncated or damaged)");

                if (WantPerTriAttribs == false) {
                    int nAttributed = 0;
                    for (int i = 0; i < tri_attribs.Length; ++i) {
                        if (tri_attribs[i] != 0)
                            nAttributed++;
                    }
                    if (nAttributed > 0)
                        emit_warning("binary STL: " + nAttributed + " triangles have attribute bytes (some writers store a colour there), "
                            + "which are not read; STLReader.WantPerTriAttribs reads them");
                }

                if (Objects.Count == 1)
                    Objects[0].TriAttribs = tri_attribs;

                foreach (STLSolid solid in Objects) {
                    check_cancel();
                    BuildMesh(solid, builder);
                }

                return new IOReadResult(IOCode.Ok, "");
            } catch (STLLimitException e) {
                return new IOReadResult(IOCode.FileParsingError, e.Message);
            } catch (OperationCanceledException) when (activeLimits != null && (activeLimits.Cancelled || activeLimits.Cancel.IsCancellationRequested)) {
                return activeLimits.CancelRead();
            } finally {
                if (activeLimits != null)
                    activeLimits.EndRead();
                activeLimits = null;
            }
        }




        /// <summary>
        /// Read ascii STL, one mesh per solid. Throws (FormatException) on unparseable vertex lines;
        /// StandardMeshReader catches this and returns GenericReaderError.
        /// </summary>
        public IOReadResult Read(TextReader reader, ReadOptions options, IMeshBuilder builder)
        {
            activeLimits = options != null ? options.Limits : null;
            if (activeLimits != null)
                activeLimits.BeginRead();
            nAppendedVertices = 0;
            nAppendedTriangles = 0;
            try {
                if (options != null && options.CustomFlags != null)
                    ParseArguments(options.CustomFlags);

                if (activeLimits != null && activeLimits.Cancel.IsCancellationRequested)
                    return activeLimits.CancelRead();

                long solidCap = 0;
                if (activeLimits != null) {
                    long maxVT = Math.Max(
                        activeLimits.HasTrianglesLimit ? activeLimits.EffectiveTrianglesCap : 0L,
                        activeLimits.HasVerticesLimit ? activeLimits.EffectiveVerticesCap : 0L);
                    if (activeLimits.HasTrianglesLimit || activeLimits.HasVerticesLimit)
                        solidCap = Math.Max(1024L, maxVT);
                    if (activeLimits.MaxElements > 0)
                        solidCap = solidCap > 0 ? Math.Min(solidCap, activeLimits.MaxElements) : activeLimits.MaxElements;
                }

                // format is just this, with facet repeated N times:
                //solid "stl_ascii"
                //  facet normal 0.722390830517 -0.572606861591 0.387650430202
                //    outer loop
                //      vertex 0.00659640412778 4.19127035141 -0.244179025292
                //      vertex -0.0458636470139 4.09951019287 -0.281960010529
                //      vertex 0.0286951716989 4.14693021774 -0.350856184959
                //    endloop
                //  endfacet
                //endsolid

                bool in_solid = false;
                bool in_facet = false;
                int vertices_in_facet = 0;
                bool saw_endsolid = false;
                int nTokenLines = 0;
                long nAsciiVertices = 0;
                long nFacets = 0;
                //bool in_loop = false;
                //int vertices_in_loop = 0;

                Objects = new List<STLSolid>();
                doubleVertices.Clear();

                int estAsciiTris = 0;
                if (reader is StreamReader sr && sr.BaseStream.CanSeek) {
                    long remBytes = Math.Max(0L, sr.BaseStream.Length - sr.BaseStream.Position);
                    long est = remBytes / 240L;
                    if (activeLimits != null) {
                        if (activeLimits.HasTrianglesLimit && est > activeLimits.EffectiveTrianglesCap)
                            est = activeLimits.EffectiveTrianglesCap;
                        if (activeLimits.MaxElements > 0 && est > activeLimits.MaxElements)
                            est = activeLimits.MaxElements;
                        if (activeLimits.HasVerticesLimit) {
                            long vCap = RebuildStrategy == Strategy.NoProcessing
                                ? activeLimits.EffectiveVerticesCap / 3L
                                : activeLimits.EffectiveVerticesCap;
                            if (est > vCap)
                                est = vCap;
                        }
                    }
                    const long MaxAsciiInitialReserveTris = 65536L;
                    if (est > MaxAsciiInitialReserveTris)
                        est = MaxAsciiInitialReserveTris;
                    estAsciiTris = (int)est;
                }
                Action<STLSolid> addSolid = (STLSolid s) => {
                    Objects.Add(s);
                };

                int nLines = 0;
                while (reader.Peek() >= 0) {
                    if (activeLimits != null && (nLines & 63) == 0 && activeLimits.Cancel.IsCancellationRequested)
                        return activeLimits.CancelRead();

                    string line = reader.ReadLine();
                    nLines++;
                    string[] tokens = line.Split( (char[])null , StringSplitOptions.RemoveEmptyEntries);
                    if (tokens.Length == 0)
                        continue;

                    nTokenLines++;
                    if (tokens[0].Equals("vertex", StringComparison.OrdinalIgnoreCase)) {
                        if (tokens.Length < 4)
                            return fail("ASCII STL line " + nLines + ": a vertex needs three numbers");
                        if (in_facet && ++vertices_in_facet > 3)
                            return fail("ASCII STL line " + nLines + ": a facet has more than three vertices");
                        if (activeLimits != null) {
                            nAsciiVertices++;
                            if (RebuildStrategy == Strategy.NoProcessing && activeLimits.HasVerticesLimit && nAsciiVertices > activeLimits.EffectiveVerticesCap)
                                return activeLimits.Exceed("ASCII STL vertex count ({0}) exceeds MaxVertices ({1})", nAsciiVertices, activeLimits.EffectiveVerticesCap);
                            long trisSoFar = (nAsciiVertices + 2L) / 3L;
                            if (activeLimits.HasTrianglesLimit && trisSoFar > activeLimits.EffectiveTrianglesCap)
                                return activeLimits.Exceed("ASCII STL triangle count ({0}) exceeds MaxTriangles ({1})", trisSoFar, activeLimits.EffectiveTrianglesCap);
                            if (activeLimits.MaxElements > 0 && trisSoFar > activeLimits.MaxElements)
                                return activeLimits.Exceed("ASCII STL element count ({0}) exceeds MaxElements ({1})", trisSoFar, activeLimits.MaxElements);
                        }
                        double x = MeshIOUtil.ParseDouble(tokens[1]);
                        double y = MeshIOUtil.ParseDouble(tokens[2]);
                        double z = MeshIOUtil.ParseDouble(tokens[3]);
                        if (ReadOptions.RejectsPosition(options, x, y, z))
                            return ReadOptions.NonFinitePosition(x, y, z);
                        if (Objects.Count == 0) {       // handle bad STL: a vertex before any solid / facet
                            addSolid(new STLSolid() { Name = "unknown_solid" });
                            in_solid = true;
                        }
                        if (estAsciiTris > 0) {
                            STLSolid cur = Objects[Objects.Count - 1];
                            cur.Vertices.Reserve(estAsciiTris * 3);
                            if (!doubleVertices.TryGetValue(cur, out DVectorArray3d d)) {
                                d = new DVectorArray3d();
                                doubleVertices[cur] = d;
                            }
                            d.Reserve(estAsciiTris * 3);
                            estAsciiTris = 0;
                        }
                        append_vertex(x, y, z);

                    // [RMS] we don't really care about these lines...
                    //} else if (tokens[0].Equals("outer", StringComparison.OrdinalIgnoreCase)) {
                    //    in_loop = true;
                    //    vertices_in_loop = 0;

                    //} else if (tokens[0].Equals("endloop", StringComparison.OrdinalIgnoreCase)) {
                    //    in_loop = false;
                            

                    } else if (tokens[0].Equals("facet", StringComparison.OrdinalIgnoreCase)) {
                        if ( in_solid == false ) {      // handle bad STL
                            addSolid(new STLSolid() { Name = "unknown_solid" });
                            in_solid = true;
                        }
                        if (in_facet && vertices_in_facet != 3)
                            return fail("ASCII STL line " + nLines + ": the facet before it has " + vertices_in_facet + " vertices, not three");
                        if (activeLimits != null) {
                            nFacets++;
                            if (activeLimits.HasTrianglesLimit && nFacets > activeLimits.EffectiveTrianglesCap)
                                return activeLimits.Exceed("ASCII STL triangle count ({0}) exceeds MaxTriangles ({1})", nFacets, activeLimits.EffectiveTrianglesCap);
                            if (activeLimits.MaxElements > 0 && nFacets > activeLimits.MaxElements)
                                return activeLimits.Exceed("ASCII STL element count ({0}) exceeds MaxElements ({1})", nFacets, activeLimits.MaxElements);
                        }
                        in_facet = true;
                        vertices_in_facet = 0;
                        // ignore facet normal

                    } else if (tokens[0].Equals("endfacet", StringComparison.OrdinalIgnoreCase)) {
                        if (in_facet && vertices_in_facet != 3)
                            return fail("ASCII STL line " + nLines + ": a facet has " + vertices_in_facet + " vertices, not three");
                        in_facet = false;


                    } else if (tokens[0].Equals("solid", StringComparison.OrdinalIgnoreCase)) {
                        if (solidCap > 0 && Objects.Count >= solidCap)
                            return activeLimits.Exceed("ASCII STL solid count ({0}) exceeds limit ({1}) derived from MaxElements/MaxTriangles/MaxVertices", Objects.Count + 1L, solidCap);
                        STLSolid newObj = new STLSolid();
                        if (tokens.Length == 2)
                            newObj.Name = tokens[1];
                        else
                            newObj.Name = "object_" + Objects.Count;
                        addSolid(newObj);
                        in_solid = true;


                    } else if (tokens[0].StartsWith("endsolid", StringComparison.OrdinalIgnoreCase)
                            || (tokens.Length > 1 && tokens[0].Equals("end", StringComparison.OrdinalIgnoreCase)
                                && tokens[1].Equals("solid", StringComparison.OrdinalIgnoreCase))) {
                        // done object
                        if (in_facet && vertices_in_facet != 3)
                            return fail("ASCII STL line " + nLines + ": a facet has " + vertices_in_facet + " vertices, not three");
                        in_facet = false;
                        in_solid = false;
                        saw_endsolid = true;
                    }
                }

                // a facet that the file ends in, a solid whose vertices do not make triangles, and a file that holds no facet and no endsolid
                // (cut off, or not an STL text file: eg a binary file) are errors, not a mesh of the complete part
                if (in_facet && vertices_in_facet != 3)
                    return fail("ASCII STL ends inside a facet that has " + vertices_in_facet + " vertices (the file is truncated)");
                foreach (STLSolid solid in Objects)
                    if (solid.Vertices.Count % 3 != 0)
                        return fail("ASCII STL solid " + solid.Name + " has " + solid.Vertices.Count + " vertices, which is not a multiple of three");
                if (nTokenLines > 0 && saw_endsolid == false && Objects.All(o => o.Vertices.Count == 0))
                    return fail("ASCII STL has no facet and no endsolid (the file is truncated, or is not an STL text file)");
                if (in_solid)
                    emit_warning("ASCII STL ends without endsolid: the file may be truncated");
                if (nTokenLines == 0)
                    emit_warning("STL file is empty");

                foreach (STLSolid solid in Objects) {
                    check_cancel();
                    BuildMesh(solid, builder);
                }

                return new IOReadResult(IOCode.Ok, "");
            } catch (STLLimitException e) {
                return new IOReadResult(IOCode.FileParsingError, e.Message);
            } catch (OperationCanceledException) when (activeLimits != null && (activeLimits.Cancelled || activeLimits.Cancel.IsCancellationRequested)) {
                return activeLimits.CancelRead();
            } finally {
                if (activeLimits != null)
                    activeLimits.EndRead();
                activeLimits = null;
            }
        }






        protected virtual void BuildMesh(STLSolid solid, IMeshBuilder builder)
        {
            if (RebuildStrategy != Strategy.NoProcessing) {
                doubledOfWeld = 0;
                duplicatesOfWeld = 0;
                repeatedCornersOfWeld = 0;
                collapsed.Clear();
                sourceTriangles.Clear();
                DMesh3 result = RebuildStrategy == Strategy.AutoBestResult ? BuildMesh_Auto(solid)
                    : RebuildStrategy == Strategy.IdenticalVertexWeld ? BuildMesh_IdenticalWeld(solid) : BuildMesh_TolerantWeld(solid, WeldTolerance);
                if (activeLimits != null) {
                    check_cancel();
                    check_vertex_cap(result.VertexCount);
                    check_triangle_cap(result.TriangleCount);
                    check_element_cap(result.VertexCount, result.TriangleCount);
                    nAppendedVertices += result.VertexCount;
                    nAppendedTriangles += result.TriangleCount;
                }
                builder.AppendNewMesh(result);
                sourceTriangles.TryGetValue(result, out meshSources);
                // (the weld has a builder of its own)
                if (builder is DMesh3Builder meshes)
                    meshes.DoubledVertices += doubledOfWeld;
                if (builder is DMesh3Builder repeats)
                    repeats.DiscardedDuplicates += duplicatesOfWeld;
                // triangles that are not in the mesh and that nothing else reports: two corners at one point in the file (any weld),
                // or welded together by a tolerance that the caller asked for (the Auto weld reports its own in restore_vanished_parts)
                int nLeftOut = repeatedCornersOfWeld + (RebuildStrategy == Strategy.TolerantVertexWeld ? collapsed.Count : 0);
                if (nLeftOut > 0)
                    emit_warning("STL: " + nLeftOut + " triangles left out, two of their corners are one vertex after welding");
            } else {
                meshSources = null;
                if (activeLimits != null) {
                    long verts = solid.Vertices.Count;
                    long tris = verts / 3;
                    check_vertex_cap(verts);
                    check_triangle_cap(tris);
                    check_element_cap(verts, tris);
                }
                BuildMesh_NoMerge(solid, builder);
                if (activeLimits != null) {
                    nAppendedVertices += solid.Vertices.Count;
                    nAppendedTriangles += solid.Vertices.Count / 3;
                }
            }

            if (WantPerTriAttribs && solid.TriAttribs != null && builder.SupportsMetaData)
                builder.AppendMetaData(PerTriAttribMetadataName, mesh_attributes(solid.TriAttribs, meshSources));
        }

        // for the welded meshes of one BuildMesh(): the triangle of the file that each triangle comes from, by triangle id
        readonly Dictionary<DMesh3, List<int>> sourceTriangles = new Dictionary<DMesh3, List<int>>();
        List<int> meshSources;

        static void record_source(List<int> sources, int tid, int fileTriangle)
        {
            if (tid == sources.Count)      // (a repeat returns the id it has, a refused one an id below 0)
                sources.Add(fileTriangle);
        }

        // the attributes of the file in the order of the triangles of the mesh: the weld leaves triangles out and appends
        // restored ones at the end (#3930)
        static DVector<short> mesh_attributes(DVector<short> fileAttributes, List<int> sources)
        {
            if (sources == null)
                return fileAttributes;
            var result = new DVector<short>(sources.Count);
            foreach (int ti in sources)
                result.Add(fileAttributes[ti]);
            return result;
        }


        protected virtual void BuildMesh_NoMerge(STLSolid solid, IMeshBuilder builder)
        {
            /*int meshID = */builder.AppendNewMesh(false, false, false, false);
            if (builder is DMesh3Builder dmb)
                dmb.ReserveActiveMesh(solid.Vertices.Count, solid.Vertices.Count / 3, solid.Vertices.Count);

            DVectorArray3d dv = double_vertices(solid);
            if (dv != null) {
                int nTrisD = dv.Count / 3;
                for (int ti = 0; ti < nTrisD; ++ti) {
                    if (activeLimits != null && (ti & 255) == 0) check_cancel();
                    Vector3d va = dv[3 * ti], vb = dv[3 * ti + 1], vc = dv[3 * ti + 2];
                    int a = builder.AppendVertex(va.x, va.y, va.z);
                    int b = builder.AppendVertex(vb.x, vb.y, vb.z);
                    int c = builder.AppendVertex(vc.x, vc.y, vc.z);
                    builder.AppendTriangle(a, b, c);
                }
                return;
            }

            DVectorArray3f vertices = solid.Vertices;
            int nTris = vertices.Count / 3;
            for ( int ti = 0; ti < nTris; ++ti ) {
                if (activeLimits != null && (ti & 255) == 0) check_cancel();
                Vector3f va = vertices[3 * ti];
                int a = builder.AppendVertex(va.x, va.y, va.z);
                Vector3f vb = vertices[3 * ti + 1];
                int b = builder.AppendVertex(vb.x, vb.y, vb.z);
                Vector3f vc = vertices[3 * ti + 2];
                int c = builder.AppendVertex(vc.x, vc.y, vc.z);

                builder.AppendTriangle(a, b, c);
            }
        }



        protected virtual DMesh3 BuildMesh_Auto(STLSolid solid)
        {
            DMesh3 fastWeldMesh = BuildMesh_IdenticalWeld(solid);
            int doubledOfFastWeld = doubledOfWeld, duplicatesOfFastWeld = duplicatesOfWeld;
            int fastWeldMesh_bdryCount;
            if (check_for_cracks(fastWeldMesh, out fastWeldMesh_bdryCount, WeldTolerance)) {
                DMesh3 tolWeldMesh = BuildMesh_TolerantWeld(solid, WeldTolerance);
                // The default 1e-6 is a length. On a small mesh it can be longer than the edges: the weld then collapses
                // triangles and would win by its smaller boundary count (#3721). Weld such a mesh relative to its size.
                // A tolerance that the caller set is used as it is. A weld that collapsed only slivers (one edge below the
                // tolerance, the others long) is right: it closes the cracks beside them too.
                double relativeTol = 1e-6 * fastWeldMesh.CachedBounds.MaxDim;
                if (WeldTolerance == MathUtil.ZeroTolerancef && relativeTol < WeldTolerance
                    && tolWeldMesh.TriangleCount < fastWeldMesh.TriangleCount && collapsed_only_slivers(fastWeldMesh) == false)
                    tolWeldMesh = BuildMesh_TolerantWeld(solid, relativeTol);
                int tolWeldMesh_bdryCount = count_boundary_edges(tolWeldMesh);

                if (tolWeldMesh_bdryCount < fastWeldMesh_bdryCount) {
                    restore_vanished_parts(solid, tolWeldMesh);
                    return tolWeldMesh;
                }
                doubledOfWeld = doubledOfFastWeld;
                duplicatesOfWeld = duplicatesOfFastWeld;

            }

            return fastWeldMesh;
        }




        protected int count_boundary_edges(DMesh3 mesh) {
            int boundary_edge_count = 0;
            foreach (int eid in mesh.BoundaryEdgeIndices()) {
                boundary_edge_count++;
            }
            return boundary_edge_count;
        }



        protected bool check_for_cracks(DMesh3 mesh, out int boundary_edge_count, double crack_tol = MathUtil.ZeroTolerancef)
        {
            boundary_edge_count = 0;
            MeshVertexSelection boundary_verts = new MeshVertexSelection(mesh);
            int step = 0;
            foreach ( int eid in mesh.BoundaryEdgeIndices() ) {
                if (activeLimits != null && (++step & 1023) == 0) check_cancel();
                Index2i ev = mesh.GetEdgeV(eid);
                boundary_verts.Select(ev.a); boundary_verts.Select(ev.b);
                boundary_edge_count++;
            }
            if (boundary_verts.Count == 0)
                return false;
            

            AxisAlignedBox3d bounds = mesh.CachedBounds;
            PointHashGrid3d<int> borderV = new PointHashGrid3d<int>(bounds.MaxDim / 128, -1);
            step = 0;
            foreach ( int vid in boundary_verts ) {
                if (activeLimits != null && (++step & 255) == 0) check_cancel();
                Vector3d v = mesh.GetVertex(vid);
                var result = borderV.FindNearestInRadius(v, crack_tol, (existing_vid) => {
                    return v.Distance(mesh.GetVertex(existing_vid));
                });
                if (result.Key != -1)
                    return true;            // we found a crack vertex!
                borderV.InsertPoint(vid, v);
            }

            // found no cracks
            return false;
        }




        protected virtual DMesh3 BuildMesh_IdenticalWeld(STLSolid solid)
        {
            DMesh3Builder builder = new DMesh3Builder();
            builder.AppendNewMesh(false, false, false, false);

            DVectorArray3d dv = double_vertices(solid);
            if (dv != null) {
                int ND = dv.Count;
                int nTrisD = ND / 3;
                int[] mapD = new int[ND];
                var uniqueD = new Dictionary<Vector3d, int>(nTrisD / 2 + 16);
                var uniquePosD = new List<Vector3d>(nTrisD / 2 + 16);
                long uniqueCount = 0;
                for (int vi = 0; vi < ND; ++vi) {
                    if (activeLimits != null && (vi & 255) == 0) check_cancel();
                    Vector3d v = dv[vi];
                    int existing_idx;
                    if (uniqueD.TryGetValue(v, out existing_idx)) {
                        mapD[vi] = existing_idx;
                    } else {
                        if (activeLimits != null) {
                            uniqueCount++;
                            check_vertex_cap(uniqueCount);
                        }
                        int vid = uniquePosD.Count;
                        uniquePosD.Add(v);
                        uniqueD[v] = vid;
                        mapD[vi] = vid;
                    }
                }
                builder.ReserveActiveMesh(uniquePosD.Count, nTrisD);
                for (int i = 0; i < uniquePosD.Count; ++i) {
                    Vector3d v = uniquePosD[i];
                    builder.AppendVertex(v.x, v.y, v.z);
                }
                append_mapped_triangles(solid, builder, mapD);
                return builder.Meshes[0];
            }

            DVectorArray3f vertices = solid.Vertices;
            int N = vertices.Count;
            int nTris = N / 3;
            int[] mapV = new int[N];

            Dictionary<Vector3f, int> uniqueV = new Dictionary<Vector3f, int>(nTris / 2 + 16);
            var uniquePosF = new List<Vector3f>(nTris / 2 + 16);
            long uniqueCountF = 0;
            for (int vi = 0; vi < N; ++vi) {
                if (activeLimits != null && (vi & 255) == 0) check_cancel();
                Vector3f v = vertices[vi];
                int existing_idx;
                if (uniqueV.TryGetValue(v, out existing_idx)) {
                    mapV[vi] = existing_idx;
                } else {
                    if (activeLimits != null) {
                        uniqueCountF++;
                        check_vertex_cap(uniqueCountF);
                    }
                    int vid = uniquePosF.Count;
                    uniquePosF.Add(v);
                    uniqueV[v] = vid;
                    mapV[vi] = vid;
                }
            }
            builder.ReserveActiveMesh(uniquePosF.Count, nTris);
            for (int i = 0; i < uniquePosF.Count; ++i) {
                Vector3f v = uniquePosF[i];
                builder.AppendVertex(v.x, v.y, v.z);
            }

            append_mapped_triangles(solid, builder, mapV);
            return builder.Meshes[0];
        }




        protected virtual DMesh3 BuildMesh_TolerantWeld(STLSolid solid, double weld_tolerance)
        {
            DMesh3Builder builder = new DMesh3Builder();
            builder.AppendNewMesh(false, false, false, false);
            int nTrisEst = solid.Vertices.Count / 3;
            builder.ReserveActiveMesh(nTrisEst / 2 + 16, nTrisEst);

            DVectorArray3d dv = double_vertices(solid);
            if (dv != null) {
                int ND = dv.Count;
                int[] mapD = new int[ND];
                AxisAlignedBox3d boundsD = AxisAlignedBox3d.Empty;
                for (int i = 0; i < ND; ++i) {
                    if (activeLimits != null && (i & 1023) == 0) check_cancel();
                    boundsD.Contain(dv[i]);
                }
                int binsD = tolerant_weld_bins(ND);
                var uniqueD = new PointHashGrid3d<int>(boundsD.MaxDim / binsD, -1);
                Vector3d[] posD = new Vector3d[ND];
                long uniqueCount = 0;
                for (int vi = 0; vi < ND; ++vi) {
                    if (activeLimits != null && (vi & 255) == 0) check_cancel();
                    Vector3d v = dv[vi];
                    var pair = uniqueD.FindNearestInRadius(v, weld_tolerance, (vid) => v.Distance(posD[vid]));
                    if (pair.Key == -1) {
                        if (activeLimits != null) {
                            uniqueCount++;
                            check_vertex_cap(uniqueCount);
                        }
                        int vid = builder.AppendVertex(v.x, v.y, v.z);
                        uniqueD.InsertPoint(vid, v);
                        mapD[vi] = vid;
                        posD[vid] = v;
                    } else {
                        mapD[vi] = pair.Key;
                    }
                }
                append_mapped_triangles(solid, builder, mapD);
                return builder.Meshes[0];
            }

            DVectorArray3f vertices = solid.Vertices;
            int N = vertices.Count;
            int[] mapV = new int[N];


            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            for (int i = 0; i < N; ++i) {
                if (activeLimits != null && (i & 1023) == 0) check_cancel();
                bounds.Contain(vertices[i]);
            }

            // [RMS] because we are only searching within tiny radius, there is really no downside to
            // using lots of bins here, except memory usage. If we don't, and the mesh has a ton of triangles
            // very close together (happens all the time on big meshes!), then this step can start
            // to take an *extremely* long time!
            int num_bins = 256;
            if (N > 100000)   num_bins = 512;
            if (N > 1000000)  num_bins = 1024;
            if (N > 2000000) num_bins = 2048;
            if (N > 5000000) num_bins = 4096;

            PointHashGrid3d<int> uniqueV = new PointHashGrid3d<int>(bounds.MaxDim / (float)num_bins, -1);
            Vector3f[] pos = new Vector3f[N];
            long uniqueCountF = 0;
            for (int vi = 0; vi < N; ++vi) {
                if (activeLimits != null && (vi & 255) == 0) check_cancel();
                Vector3f v = vertices[vi];

                var pair = uniqueV.FindNearestInRadius(v, weld_tolerance, (vid) => {
                    return v.Distance(pos[vid]);
                });
                if (pair.Key == -1) {
                    if (activeLimits != null) {
                        uniqueCountF++;
                        check_vertex_cap(uniqueCountF);
                    }
                    int vid = builder.AppendVertex(v.x, v.y, v.z);
                    uniqueV.InsertPoint(vid, v);
                    mapV[vi] = vid;
                    pos[vid] = v;
                } else {
                    mapV[vi] = pair.Key;
                }
            }

            append_mapped_triangles(solid, builder, mapV);
            return builder.Meshes[0];
        }



        // the bins of the tolerant weld's hash grid, as in BuildMesh_TolerantWeld
        static int tolerant_weld_bins(int N)
        {
            int num_bins = 256;
            if (N > 100000) num_bins = 512;
            if (N > 1000000) num_bins = 1024;
            if (N > 2000000) num_bins = 2048;
            if (N > 5000000) num_bins = 4096;
            return num_bins;
        }

        // the triangles with three different corners that the last weld collapsed (index in the solid), and its vertex map
        List<int> collapsed = new List<int>();
        int[] collapsedMap;

        // A weld that closes cracks drops the slivers in them, which touch what stays. A closed part all of
        // whose triangles it drops is not a crack: its triangles are put back, welded only where their corners are equal
        // (#3737). An open part (a loose sliver) would open a model that the weld closed, and a tolerance that the caller
        // set is used as it is: those and the other dropped triangles are counted in a warning.
        void restore_vanished_parts(STLSolid solid, DMesh3 mesh)
        {
            if (collapsed.Count == 0)
                return;
            int[] mapV = collapsedMap;

            // parts of the dropped triangles: connected through welded vertices
            var parent = new Dictionary<int, int>();
            Func<int, int> find = (v) => {
                while (parent.TryGetValue(v, out int u) && u != v) {
                    parent[v] = parent.TryGetValue(u, out int w) ? w : u;
                    v = parent[v];
                }
                return v;
            };
            int step = 0;
            foreach (int ti in collapsed) {
                if ((++step & 1023) == 0) check_cancel();
                int a = find(mapV[3 * ti]);
                parent[a] = a;
                for (int j = 1; j < 3; ++j) {
                    int b = find(mapV[3 * ti + j]);
                    parent[b] = a;
                }
            }
            var touching = new HashSet<int>();      // parts that share a vertex with a triangle that stayed
            step = 0;
            foreach (int v in new List<int>(parent.Keys)) {
                if ((++step & 1023) == 0) check_cancel();
                if (mesh.GetVtxEdgeCount(v) > 0)
                    touching.Add(find(v));
            }

            DVectorArray3d dv = double_vertices(solid);
            Func<int, Vector3d> corner = (i) => (dv != null ? dv[i] : (Vector3d)solid.Vertices[i]) + Vector3d.Zero;    // (-0 is 0)
            var skip = new HashSet<int>();          // parts that touch what stays, or are not closed
            var idAt = new Dictionary<Vector3d, int>();
            var edgeUses = new Dictionary<Index2i, int>();
            var edgePart = new Dictionary<Index2i, int>();
            var cornersOf = new Dictionary<int, HashSet<int>>();
            step = 0;
            foreach (int ti in collapsed) {
                if ((++step & 1023) == 0) check_cancel();
                int part = find(mapV[3 * ti]);
                if (WeldTolerance != MathUtil.ZeroTolerancef || touching.Contains(part)) {
                    skip.Add(part);
                    continue;
                }
                Index3i t = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = corner(3 * ti + j);
                    if (idAt.TryGetValue(p, out int id) == false)
                        idAt[p] = id = idAt.Count;
                    t[j] = id;
                }
                if (cornersOf.TryGetValue(part, out HashSet<int> ids) == false)
                    cornersOf[part] = ids = new HashSet<int>();
                ids.Add(t.a); ids.Add(t.b); ids.Add(t.c);
                for (int j = 0; j < 3; ++j) {
                    var e = new Index2i(Math.Min(t[j], t[(j + 1) % 3]), Math.Max(t[j], t[(j + 1) % 3]));
                    edgeUses[e] = edgeUses.TryGetValue(e, out int n) ? n + 1 : 1;
                    edgePart[e] = part;
                }
            }
            step = 0;
            foreach (var e in edgeUses) {
                if ((++step & 1023) == 0) check_cancel();
                if (e.Value != 2)
                    skip.Add(edgePart[e.Key]);
            }
            step = 0;
            foreach (var c in cornersOf) {
                if ((++step & 1023) == 0) check_cancel();
                if (c.Value.Count < 4)      // a sliver and its back side: closed, but flat
                    skip.Add(c.Key);
            }

            var vertexAt = new Dictionary<Vector3d, int>();
            var lost = new List<int>();
            step = 0;
            foreach (int ti in collapsed) {
                if ((++step & 1023) == 0) check_cancel();
                if (skip.Contains(find(mapV[3 * ti])))
                    continue;
                lost.Add(ti);
                for (int j = 0; j < 3; ++j)
                    vertexAt[mesh.GetVertex(mapV[3 * ti + j])] = mapV[3 * ti + j];
            }
            step = 0;
            foreach (int ti in lost) {
                if ((++step & 1023) == 0) check_cancel();
                Index3i t = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = corner(3 * ti + j);
                    if (vertexAt.TryGetValue(p, out int vid) == false)
                        vertexAt[p] = vid = mesh.AppendVertex(p);
                    t[j] = vid;
                }
                int tid = mesh.AppendTriangle(t);
                if (tid < 0)     // (a third triangle on an edge, or a repeat: on its own vertices)
                    tid = mesh.AppendTriangle(mesh.AppendVertex(corner(3 * ti)), mesh.AppendVertex(corner(3 * ti + 1)), mesh.AppendVertex(corner(3 * ti + 2)));
                if (sourceTriangles.TryGetValue(mesh, out List<int> sources))
                    record_source(sources, tid, ti);
            }
            int nDropped = collapsed.Count - lost.Count;
            if (nDropped > 0)
                emit_warning("STL weld dropped " + nDropped + " triangles thinner than the weld tolerance");
        }

        // of the triangles that the last weld collapsed: the shortest longest edge, and the summed area
        double collapsedMinLongestEdge = 0, collapsedArea = 0;

        // whether the last weld collapsed no triangle that is small in every direction, and next to no area
        bool collapsed_only_slivers(DMesh3 mesh)
        {
            double area = 0;
            foreach (int tid in mesh.TriangleIndices())
                area += mesh.GetTriArea(tid);
            return collapsedMinLongestEdge > 10 * WeldTolerance && collapsedArea < 1e-3 * area;
        }

        // the triangles of the last weld with two corners at one point in the file itself
        int repeatedCornersOfWeld = 0;

        // the vertices that the last weld doubled because they had too many triangles (DMesh3Builder.DoubledVertices)
        int doubledOfWeld = 0;
        int duplicatesOfWeld = 0;

        void append_mapped_triangles(STLSolid solid, DMesh3Builder builder, int[] mapV)
        {
            collapsedMinLongestEdge = double.MaxValue;
            collapsedArea = 0;
            collapsed.Clear();
            collapsedMap = mapV;
            repeatedCornersOfWeld = 0;
            DVectorArray3d dv = double_vertices(solid);
            int nTris = solid.Vertices.Count / 3;
            List<int> sources = sourceTriangles[builder.Meshes[0]] = new List<int>();
            for (int ti = 0; ti < nTris; ++ti) {
                if (activeLimits != null && (ti & 255) == 0) check_cancel();
                int a = mapV[3 * ti];
                int b = mapV[3 * ti + 1];
                int c = mapV[3 * ti + 2];
                if (a == b || a == c || b == c) {   // don't try to add degenerate triangles
                    Vector3d va = dv != null ? dv[3 * ti] : (Vector3d)solid.Vertices[3 * ti];
                    Vector3d vb = dv != null ? dv[3 * ti + 1] : (Vector3d)solid.Vertices[3 * ti + 1];
                    Vector3d vc = dv != null ? dv[3 * ti + 2] : (Vector3d)solid.Vertices[3 * ti + 2];
                    if (va != vb && va != vc && vb != vc) {
                        double longest = Math.Max(va.Distance(vb), Math.Max(vb.Distance(vc), vc.Distance(va)));
                        collapsed.Add(ti);
                        collapsedMinLongestEdge = Math.Min(collapsedMinLongestEdge, longest);
                        collapsedArea += MathUtil.Area(va, vb, vc);
                    } else {
                        ++repeatedCornersOfWeld;
                    }
                    continue;
                }
                record_source(sources, builder.AppendTriangle(a, b, c), ti);
            }
            doubledOfWeld = builder.DoubledVertices;
            duplicatesOfWeld = builder.DiscardedDuplicates;
        }





        // a damaged file: the warning and the error result
        IOReadResult fail(string sMessage)
        {
            emit_warning(sMessage);
            return new IOReadResult(IOCode.FileParsingError, sMessage);
        }

        private void emit_warning(string sMessage)
        {
            string sPrefix = sMessage.Substring(0, 15);
            int nCount = warningCount.ContainsKey(sPrefix) ? warningCount[sPrefix] : 0;
            nCount++; warningCount[sPrefix] = nCount;
            if (nCount > 10)
                return;
            else if (nCount == 10)
                sMessage += " (additional message surpressed)";

            var e = warningEvent;
            if (e != null)
                e(sMessage, null);
        }

    }
}
