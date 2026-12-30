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
	//
	// Parse ascii OFF mesh format, into one mesh. Polygons are fan-triangulated, one with an inward corner by ear clipping, vertex colors are ignored.
	// https://en.wikipedia.org/wiki/OFF_(file_format)
	// Internal; use StandardMeshReader with a .off file.
	// 
    class OFFReader : IMeshReader
    {
        // connect to this to get warning messages
		public event ParsingMessagesHandler warningEvent;

        //int nWarningLevel = 0;      // 0 == no diagnostics, 1 == basic, 2 == crazy
        Dictionary<string, int> warningCount = new Dictionary<string, int>();


        // white space, NUL and the end-of-file mark of old tools (Ctrl-Z) after the data are not data
        static readonly char[] padding = new char[] { ' ', '\t', '\r', '\n', '\f', '\v', '\0', '\x1a' };

        public IOReadResult Read(BinaryReader reader, ReadOptions options, IMeshBuilder builder)
        {
            return new IOReadResult(IOCode.FormatNotSupportedError, "binary read not supported for OFF format");
        }

        public IOReadResult Read(TextReader reader, ReadOptions options, IMeshBuilder builder)
        {
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            try {
                return read_impl(reader, options, builder, limits);
            } finally {
                if (limits != null)
                    limits.EndRead();
            }
        }

        IOReadResult read_impl(TextReader reader, ReadOptions options, IMeshBuilder builder, MeshReadLimits limits)
        {
			// format is:
			//
			// OFF
			// VCOUNT TCOUNT     (2 ints)
			// x y z
			// ...
			// 3 va vb vc
			// ...
			//

            // header: [ST][C][N]OFF (texture coordinates, colors, normals follow the vertex coordinates and are
            // ignored), optionally after comment lines and with the counts on the same line. 4OFF / nOFF (other
            // dimensions) and binary OFF are not supported.
            if (limits != null && limits.Cancel.IsCancellationRequested)
                return limits.CancelRead();

            int nLines = 0;
            string[] header = null;
            while (reader.Peek() >= 0) {
                if (limits != null && (nLines & 63) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                string line = reader.ReadLine();
                nLines++;
                string[] tokens = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (tokens.Length == 0 || tokens[0].StartsWith("#"))
                    continue;
                header = tokens;
                break;
            }
            if (header == null || header[0].EndsWith("OFF") == false
                || header[0].Substring(0, header[0].Length - 3).Any(ch => "STCN".IndexOf(ch) < 0))
                return new IOReadResult(IOCode.FileParsingError, "ascii OFF file must start with an OFF header ([ST][C][N]OFF)");
            if (header.Length > 1 && header[1] == "BINARY")
                return new IOReadResult(IOCode.FormatNotSupportedError, "binary OFF is not supported");

            string prefix = header[0].Substring(0, header[0].Length - 3);
            var notRead = new List<string>();
            if (prefix.Contains("C"))
                notRead.Add("vertex colours");
            if (prefix.Contains("N"))
                notRead.Add("vertex normals");
            if (prefix.Contains("ST"))
                notRead.Add("texture coordinates");
            bool faceColours = false, extraVertexValues = false;

            int nVertexCount = 0;
            int nTriangleCount = 0;

            string[] counts = header.Length >= 3 ? header.Skip(1).ToArray() : null;
            while (counts == null && reader.Peek() >= 0) {
                if (limits != null && (nLines & 63) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                string line = reader.ReadLine();
                nLines++;
                string[] tokens = line.Split( (char[])null , StringSplitOptions.RemoveEmptyEntries);
                if (tokens.Length == 0)
                    continue;

                if (tokens[0].StartsWith("#"))
                    continue;

                if ( tokens.Length < 2 || tokens.Length > 3 )
                    return new IOReadResult(IOCode.FileParsingError, "first non-comment line of OFF must be vertex/tri/edge counts, found: " + line);
                counts = tokens;
            }
            if (counts == null)
                return new IOReadResult(IOCode.FileParsingError, "OFF file has no vertex/tri/edge counts");
            if (limits != null) {
                if (limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                long lVerts, lTris;
                if (!long.TryParse(counts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out lVerts)
                    || !long.TryParse(counts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out lTris)) {
                    return new IOReadResult(IOCode.FileParsingError, "OFF file has invalid vertex or face count");
                }
                if (lVerts < 0 || lTris < 0)
                    return new IOReadResult(IOCode.FileParsingError, "OFF file has a negative vertex or face count");
                if (limits.HasVerticesLimit && lVerts > limits.EffectiveVerticesCap)
                    return limits.Exceed("OFF vertex count ({0}) exceeds MaxVertices ({1})", lVerts, limits.EffectiveVerticesCap);
                if (limits.HasTrianglesLimit && lTris > limits.EffectiveTrianglesCap)
                    return limits.Exceed("OFF triangle count ({0}) exceeds MaxTriangles ({1})", lTris, limits.EffectiveTrianglesCap);
                if (limits.MaxElements > 0 && (lTris > limits.MaxElements - lVerts))
                    return limits.Exceed("OFF element count exceeds MaxElements ({0})", limits.MaxElements);
                if (lVerts > int.MaxValue || lTris > int.MaxValue)
                    return new IOReadResult(IOCode.FileParsingError, "OFF vertex or face count exceeds Int32.MaxValue");
                nVertexCount = (int)lVerts;
                nTriangleCount = (int)lTris;
            } else {
                nVertexCount = int.Parse(counts[0], CultureInfo.InvariantCulture);
                nTriangleCount = int.Parse(counts[1], CultureInfo.InvariantCulture);
                if (nVertexCount < 0 || nTriangleCount < 0)
                    return new IOReadResult(IOCode.FileParsingError, "OFF file has a negative vertex or face count");
            }
            //int nEdgeCount = int.Parse(counts[2], CultureInfo.InvariantCulture);


            // vertices and triangles are collected first and given to the builder once the whole file has been read, so that a read
            // that fails leaves no partial mesh in the builder (the counts of the header are not used to allocate)
            var vertices = new List<double>();
            var triangles = new List<int>();
            var notFlat = new PolygonTriangles.NotFlatFaces();

            int vi = 0;
            while ( vi < nVertexCount && reader.Peek() >= 0 ) {
                if (limits != null && (nLines & 63) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                string line = reader.ReadLine();
                nLines++;
                string[] tokens = line.Split( (char[])null , StringSplitOptions.RemoveEmptyEntries);
                if (tokens.Length == 0)
                    continue;

                if (tokens[0].StartsWith("#"))
                    continue;

                // further values on the line (normal, color, texture coordinates) are ignored
                if ( tokens.Length < 3 )
                    return new IOReadResult(IOCode.FileParsingError, "found invalid OFF vertex line: " + line);

                if (tokens.Length > 3 && tokens[3].StartsWith("#") == false)
                    extraVertexValues = true;

                double x = MeshIOUtil.ParseDouble(tokens[0]);
                double y = MeshIOUtil.ParseDouble(tokens[1]);
                double z = MeshIOUtil.ParseDouble(tokens[2]);
                if (ReadOptions.RejectsPosition(options, x, y, z))
                    return ReadOptions.NonFinitePosition(x, y, z);
                vertices.Add(x); vertices.Add(y); vertices.Add(z);
                vi++;
            }
            if (vi < nVertexCount)
                return new IOReadResult(IOCode.FileParsingError,
                    string.Format("File specified {0} vertices but only found {1}", nVertexCount, vi));


            int ti = 0;
            long totalTris = 0;
            while ( ti < nTriangleCount && reader.Peek() >= 0 ) {
                if (limits != null && (nLines & 63) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                string line = reader.ReadLine();
                nLines++;
                string[] tokens = line.Split( (char[])null , StringSplitOptions.RemoveEmptyEntries);
                if (tokens.Length == 0)
                    continue;

                if (tokens[0].StartsWith("#"))
                    continue;

                // a face line that cannot be read, or names a vertex the file does not have, is an error: skipping it would
                // return a mesh that lacks a face with status Ok
                int nV;
                if ( tokens.Length < 4 || int.TryParse(tokens[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out nV) == false
                        || nV < 3 || nV > tokens.Length - 1 )      // (not nV + 1: overflows for nV = int.MaxValue)
                    return new IOReadResult(IOCode.FileParsingError, "OFF line " + nLines + ": invalid face line: " + line);

                if (limits != null) {
                    long faceTris = nV - 2;
                    if (limits.HasTrianglesLimit && faceTris > limits.EffectiveTrianglesCap - totalTris)
                        return limits.Exceed("OFF triangle count exceeds MaxTriangles ({0})", limits.EffectiveTrianglesCap);
                    totalTris += faceTris;
                    if (limits.MaxElements > 0 && totalTris > limits.MaxElements - nVertexCount)
                        return limits.Exceed("OFF element count exceeds MaxElements ({0})", limits.MaxElements);
                }

                // values after the indices of a face are its colour
                if (tokens.Length > nV + 1 && tokens[nV + 1].StartsWith("#") == false)
                    faceColours = true;

                // polygons with more than 3 vertices are triangulated as a fan, one with an inward corner by ears
                int[] poly = new int[nV];
                for (int j = 0; j < nV; ++j) {
                    if (int.TryParse(tokens[j + 1], NumberStyles.Integer, CultureInfo.InvariantCulture, out poly[j]) == false)
                        return new IOReadResult(IOCode.FileParsingError, "OFF line " + nLines + ": invalid vertex index in face line: " + line);
                    if (poly[j] < 0 || poly[j] >= nVertexCount)
                        return new IOReadResult(IOCode.FileParsingError, string.Format(
                            "OFF line {0}: a face uses vertex {1}, the file has {2} vertices", nLines, poly[j], nVertexCount));
                }
                List<Index3i> ears = null;
                if (nV > 3) {
                    var corners = new Vector3d[nV];
                    for (int j = 0; j < nV; ++j)
                        corners[j] = new Vector3d(vertices[3 * poly[j]], vertices[3 * poly[j] + 1], vertices[3 * poly[j] + 2]);
                    notFlat.Add(corners);
                    ears = PolygonTriangles.Ears(corners, out bool overlaps);
                    if (overlaps)
                        emit_warning("OFF face with an inward corner could not be split (line " + nLines + "): its triangles overlap");
                }
                if (ears != null) {
                    foreach (Index3i t in ears) {
                        triangles.Add(poly[t.a]); triangles.Add(poly[t.b]); triangles.Add(poly[t.c]);
                    }
                } else {
                    for (int j = 1; j + 1 < nV; ++j) {
                        triangles.Add(poly[0]); triangles.Add(poly[j]); triangles.Add(poly[j + 1]);
                    }
                }
                ti++;
            }
            if (ti < nTriangleCount)
                return new IOReadResult(IOCode.FileParsingError,
                    string.Format("File specified {0} faces but only found {1}", nTriangleCount, ti));

            // data after the declared faces: the counts are too small, or the file is not what its header says
            string rest;
            int restLines = 0;
            while ((rest = reader.ReadLine()) != null) {
                if (limits != null && (restLines++ & 63) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                string trimmed = rest.Trim(padding);
                if (trimmed.Length > 0 && trimmed[0] != '#') {
                    emit_warning("OFF file has data after the declared vertices and faces, which is ignored");
                    break;
                }
            }

            if (notFlat.Count > 0)
                emit_warning("OFF: " + notFlat.Message);
            // values that the header does not announce (colours written after a plain OFF header)
            if (extraVertexValues && notRead.Count == 0)
                notRead.Add("values after the vertex coordinates");
            if (faceColours)
                notRead.Add("face colours");
            if (notRead.Count > 0)
                emit_warning("OFF: " + string.Join(", ", notRead) + " are not read");

            if (limits != null && limits.Cancel.IsCancellationRequested)
                return limits.CancelRead();
            builder.AppendNewMesh(false, false, false, false);
            if (builder is DMesh3Builder dmb)
                dmb.ReserveActiveMesh(vertices.Count / 3, triangles.Count / 3);
            for (int k = 0; k < vertices.Count; k += 3) {
                if (limits != null && (k & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                builder.AppendVertex(vertices[k], vertices[k + 1], vertices[k + 2]);
            }
            for (int k = 0; k < triangles.Count; k += 3) {
                if (limits != null && (k & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                builder.AppendTriangle(triangles[k], triangles[k + 1], triangles[k + 2]);
            }
            
            return new IOReadResult(IOCode.Ok, "");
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
