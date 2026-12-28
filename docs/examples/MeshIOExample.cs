using System.Collections.Generic;
using System.IO;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Mesh I/O: write a mesh as PLY, 3MF and GLB and read it back. StandardMeshReader / StandardMeshWriter
    /// pick the format from the file extension and report errors as an IOCode (they do not throw).
    /// </summary>
    public static class MeshIOExample
    {
        /// <summary> Writes a sphere in each format to directory, reads each file back, returns the meshes by extension. </summary>
        public static Dictionary<string, DMesh3> Run(string directory)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(500000, 5000000, 30));   // eg UTM coordinates

            // always start from WriteOptions.Defaults (a struct: new WriteOptions() has 0 precision digits)
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteBinary = true;          // binary PLY (and STL)
            options.bPerVertexNormals = true;     // PLY, glTF and OBJ write normals

            var result = new Dictionary<string, DMesh3>();
            foreach (string ext in new[] { "ply", "3mf", "glb" }) {
                string path = Path.Combine(directory, "sphere." + ext);
                IOWriteResult written = StandardMeshWriter.WriteMesh(path, sphere, options);
                if (written.code != IOCode.Ok)
                    throw new IOException(written.message);

                // ReadFile returns every mesh of the file (3MF: one per build item, glTF: one per mesh node)
                var builder = new DMesh3Builder();
                IOReadResult read = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
                if (read.code != IOCode.Ok)
                    throw new IOException(read.message);
                result[ext] = builder.Meshes[0];
                // one mesh per part: StandardMeshReader.ReadMeshes(path); the whole file as one mesh: ReadMergedMesh(path)
                // (both null on error); ReadMesh(path) is for files that hold one mesh and refuses 3MF and glTF
            }
            return result;
        }

        /// <summary>
        /// float32 output (binary STL; glTF/GLB and 3MF when a consumer reads floats) loses precision at UTM-sized
        /// coordinates: a float32 has 24 mantissa bits, so at 5,000,000 m the spacing is 0.5 m. Recentre before
        /// writing, keep the offset, and add it back after reading. Returns the vertex error of a binary STL
        /// round trip, written directly and written recentred.
        /// </summary>
        public static (double direct, double recentred) Float32RoundTrip(string directory)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(500000, 5000000, 30));

            WriteOptions options = WriteOptions.Defaults;
            options.bWriteBinary = true;

            // direct: every coordinate is rounded to float32 at its full size
            DMesh3 back = WriteAndRead(Path.Combine(directory, "direct.stl"), sphere, options);
            double direct = VertexError(sphere, back, Vector3d.Zero);

            // recentred: write a copy moved to the bounding box centre, add the centre back after reading
            Vector3d center = sphere.GetBounds().Center;
            DMesh3 local = new DMesh3(sphere);
            MeshTransforms.Translate(local, -center);
            back = WriteAndRead(Path.Combine(directory, "local.stl"), local, options);
            double recentred = VertexError(sphere, back, center);
            return (direct, recentred);
        }

        static DMesh3 WriteAndRead(string path, DMesh3 mesh, WriteOptions options)
        {
            IOWriteResult written = StandardMeshWriter.WriteMesh(path, mesh, options);
            if (written.code != IOCode.Ok)
                throw new IOException(written.message);
            DMesh3 back = StandardMeshReader.ReadMesh(path);
            if (back == null)
                throw new IOException("read failed: " + path);
            return back;
        }

        // largest distance of a read-back vertex (plus offset) from the surface of the expected mesh
        static double VertexError(DMesh3 expected, DMesh3 actual, Vector3d offset)
        {
            DMeshAABBTree3 tree = new DMeshAABBTree3(expected, true);
            double maxSqr = 0;
            foreach (int vid in actual.VertexIndices()) {
                double distSqr;
                tree.FindNearestTriangle(actual.GetVertex(vid) + offset, out distSqr);
                maxSqr = System.Math.Max(maxSqr, distSqr);
            }
            return System.Math.Sqrt(maxSqr);
        }

        /// <summary>
        /// Writes multiple named parts into a single .3mf file via StandardMeshWriter.WriteFile
        /// and reads every build item back with StandardMeshReader.ReadMeshes.
        /// </summary>
        public static List<DMesh3> WriteAndReadMultiMesh3mf(string directory)
        {
            DMesh3 partA = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 partB = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(6, 0, 0), Vector3d.One) }.Generate().MakeDMesh();

            string path = Path.Combine(directory, "plate.3mf");
            var meshes = new List<WriteMesh> {
                new WriteMesh(partA, "part_a"),
                new WriteMesh(partB, "part_b")
            };
            IOWriteResult written = StandardMeshWriter.WriteFile(path, meshes, WriteOptions.Defaults);
            if (written.code != IOCode.Ok)
                throw new IOException(written.message);

            List<DMesh3> loaded = StandardMeshReader.ReadMeshes(path);
            if (loaded == null)
                throw new IOException("failed to read multi-mesh 3MF: " + path);
            return loaded;
        }

        /// <summary>
        /// Captures non-fatal reader warnings by instantiating StandardMeshReader, attaching warningEvent,
        /// setting MeshBuilder, and calling the instance Read method.
        /// </summary>
        public static IOReadResult ReadWithWarnings(string directory, out DMesh3 mesh, out List<string> warnings)
        {
            string path = Path.Combine(directory, "extra_data.off");
            File.WriteAllText(path, "OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n3 0 1 2\n");

            warnings = new List<string>();
            List<string> captured = warnings;
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            reader.warningEvent += (message, extra) => captured.Add(message);

            IOReadResult res = reader.Read(path, ReadOptions.Defaults);
            mesh = builder.Meshes.Count > 0 ? builder.Meshes[0] : null;
            return res;
        }
    }
}
