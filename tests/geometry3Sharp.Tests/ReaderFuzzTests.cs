using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Seeded fuzzing of the mesh readers (docs/internal/QA.md): valid files written by our writers, mutated (flipped and inserted
    /// bytes, truncation, duplicated slices, extreme numbers in text formats), read through StandardMeshReader. Each read
    /// must return within a time budget, must not throw, must stay within an allocation budget relative to the input
    /// size, and a read that reports Ok must give valid meshes whose size is bounded by the input. A failure message
    /// names the format, seed and mutation, so that the case can be replayed (and turned into an example test).
    /// </summary>
    public class ReaderFuzzTests
    {
        // 150 cases per format in the normal suite (about 2 s); G3_FUZZ_CASES=n runs more, eg in a scheduled job
        static readonly int CasesPerFormat = int.TryParse(Environment.GetEnvironmentVariable("G3_FUZZ_CASES"), out int n) && n > 0 ? n : 150;
        // (a limit per input for a hang, not for speed: the reads take milliseconds; a loaded net48 runner needs the margin)
        static readonly TimeSpan TimeBudget = TimeSpan.FromSeconds(30);

        static readonly string[] ExtremeNumbers = {
            "1e400", "-1e400", "NaN", "nan", "inf", "-0", "1,5", "2147483647", "2147483648", "-2147483649",
            "4294967296", "99999999999999999999", "-1", "0", "1e-320", "0x10", "", "1e", "--1",
            // long digit strings, signed zeros and range limits: the exact decimal parser (docs/internal/design/DETERMINISM.md C2)
            "5.6348333975312060066e-8", "-0.0", "0.1000000000000000055511151231257827", "1.7976931348623159e308", "4.9406564584124654e-324",
            "9007199254740993", "+.5e1", "123456789012345678901234567890e-30", "1e-400", ".e5", "1e+"
        };

        static readonly Type[] ParseErrorTypes = {
            typeof(Exception), typeof(FormatException), typeof(EndOfStreamException), typeof(InvalidDataException),
            typeof(IOException), typeof(System.Xml.XmlException), typeof(NotSupportedException), typeof(OverflowException)
        };

        static MeshFormatReader FormatReader(string extension)
        {
            switch (extension) {
                case "obj": return new OBJFormatReader();
                case "obj-groups-mtl": return new OBJFormatReader();
                case "obj-continued": return new OBJFormatReader();    // every v* and f line continued with a \ after its first number
                case "off": return new OFFFormatReader();
                case "stl": return new STLFormatReader();
                case "ply": return new PLYFormatReader();
                case "ply-points": return new PLYFormatReader();       // a PLY file without faces: a point cloud
                case "xyz": return new XYZFormatReader();
                case "xyz-points": return new XYZFormatReader();       // positions only
                case "3mf": return new ThreeMFFormatReader();
                case "3mf-ext": return new ThreeMFFormatReader();   // basematerials, m:colorgroup, t:trianglesets, and b:beamlattice
                case "glb": return new GLTFFormatReader();
                case "glb-materials": return new GLTFFormatReader();
                case "gltf": return new GLTFFormatReader();       // the text container, buffers embedded as data URIs
                case "gltf-materials": return new GLTFFormatReader();
                case "g3mesh": return new BinaryG3FormatReader();
            }
            throw new ArgumentException(extension);
        }

        // polygon readers (PolyMeshIO, the faces stay whole): the extension names the format, "poly-obj" / "poly-ply"
        static bool IsPoly(string extension) => extension.StartsWith("poly-");

        static byte[] WritePoly(string extension, bool binary)
        {
            DPolyMesh mesh = PolyMeshTestUtil.QuadsAndNgons();
            var ms = new MemoryStream();
            if (extension == "poly-obj") {
                var w = new StreamWriter(ms, new UTF8Encoding(false));
                Assert.Equal(IOCode.Ok, PolyMeshIO.WriteOBJ(w, mesh).code);
                w.Flush();
            } else if (binary) {
                var w = new BinaryWriter(ms);
                Assert.Equal(IOCode.Ok, PolyMeshIO.WritePLY(w, mesh).code);
                w.Flush();
            } else {
                var w = new StreamWriter(ms, new UTF8Encoding(false));
                Assert.Equal(IOCode.Ok, PolyMeshIO.WritePLY(w, mesh).code);
                w.Flush();
            }
            return ms.ToArray();
        }

        // a font (PolygonFont2d.ReadFont, #1615): two characters, one with a hole
        static byte[] WriteFont()
        {
            var font = new PolygonFont2d();
            var square = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4) });
            var hole = new Polygon2d(new[] { new Vector2d(1, 1), new Vector2d(1, 3), new Vector2d(3, 3), new Vector2d(3, 1) });
            var withHole = new GeneralPolygon2d(square); withHole.AddHole(hole, false, false);
            font.AddCharacter("A", new[] { withHole });
            font.AddCharacter("B", new[] { new GeneralPolygon2d(square), new GeneralPolygon2d(hole) });
            var ms = new MemoryStream();
            var w = new BinaryWriter(ms);
            PolygonFont2d.Store(font, w);
            w.Flush();
            return ms.ToArray();
        }

        static byte[] WriteObjGroupsMtl()
        {
            DMesh3 mesh = MeshFormatTestUtil.AttributeSphere(new Vector3d(1, 2, 3));
            var triToMat = new IndexMap(false, mesh.MaxTriangleID);
            var wm = new WriteMesh(mesh) {
                Materials = new List<GenericMaterial> {
                    new OBJMaterial { name = "matA", Kd = new Vector3f(1, 0, 0) },
                    new OBJMaterial { name = "matB", Kd = new Vector3f(0, 1, 0) }
                },
                TriToMaterialMap = triToMat
            };
            int k = 0;
            foreach (int ti in mesh.TriangleIndices()) {
                mesh.SetTriangleGroup(ti, (k % 3) + 1);
                triToMat[ti] = k % 2;
                k++;
            }
            var writer = new OBJWriter {
                OpenStreamF = _ => new MemoryStream(),
                CloseStreamF = s => s.Dispose()
            };
            WriteOptions opts = WriteOptions.Defaults;
            opts.bWriteGroups = true;
            opts.bWriteMaterials = true;
            opts.MaterialFilePath = "fuzz.mtl";
            var ms = new MemoryStream();
            using (var sw = new StreamWriter(ms, new UTF8Encoding(false), 4096, true)) {
                Assert.Equal(IOCode.Ok, writer.Write(sw, new List<WriteMesh> { wm }, opts).code);
            }
            return ms.ToArray();
        }

        static byte[] WriteGltfMaterials(bool binary)
        {
            DMesh3 mesh = MeshFormatTestUtil.AttributeSphere(new Vector3d(1, 2, 3));
            var triToMat = new IndexMap(false, mesh.MaxTriangleID);
            int k = 0;
            foreach (int ti in mesh.TriangleIndices()) {
                triToMat[ti] = k % 2;
                k++;
            }
            var embeddedPng = new PbrImageData(
                new byte[] { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 1, 2, 3, 4 },
                "image/png", "albedo");
            var mat0 = new PbrMaterial {
                name = "fuzz_metal",
                BaseColorFactor = new Vector4f(0.25f, 0.5f, 0.75f, 1.0f),
                MetallicFactor = 0.85f,
                RoughnessFactor = 0.2f,
                EmissiveFactor = new Vector3f(0.1f, 0.05f, 0.0f),
                BaseColorImage = embeddedPng,
                NormalTextureUri = "normal.png"
            };
            var mat1 = new PbrMaterial {
                name = "fuzz_mask",
                BaseColorFactor = new Vector4f(0.1f, 0.7f, 0.2f, 0.9f),
                MetallicFactor = 0.0f,
                RoughnessFactor = 0.6f,
                AlphaMode = PbrAlphaMode.Mask,
                AlphaCutoff = 0.4f,
                DoubleSided = true,
                BaseColorImage = embeddedPng
            };
            var wm = new WriteMesh(mesh, "mat_sphere") {
                Materials = new List<GenericMaterial> { mat0, mat1 },
                TriToMaterialMap = triToMat
            };
            WriteOptions opts = MeshFormatTestUtil.AllAttributes(binary);
            opts.bWriteMaterials = true;
            var writer = new GLTFWriter { WriteMaterials = true };
            if (binary) {
                using (var ms = new MemoryStream()) {
                    Assert.Equal(IOCode.Ok, writer.WriteGLB(ms, new List<WriteMesh> { wm }, opts).code);
                    return ms.ToArray();
                }
            } else {
                var sw = new StringWriter();
                Assert.Equal(IOCode.Ok, writer.WriteGLTF(sw, new List<WriteMesh> { wm }, opts).code);
                return Encoding.UTF8.GetBytes(sw.ToString());
            }
        }

        static byte[] WriteThreeMFExt()
        {
            DMesh3 mesh = MeshFormatTestUtil.AttributeSphere(new Vector3d(1, 2, 3));
            mesh.EnableTriangleGroups();
            var triProps = new List<ThreeMFTriangleProperty>(mesh.TriangleCount);
            int k = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                mesh.SetTriangleGroup(tid, (k % 2) + 1);
                triProps.Add((k % 2 == 0) ? new ThreeMFTriangleProperty(1, k % 2) : new ThreeMFTriangleProperty(2, 0, 1, 0));
                k++;
            }
            var lattice = new BeamLattice3 { DefaultRadius = 0.2, DefaultCapMode = BeamLatticeCapMode.Sphere };
            lattice.Nodes.Add(new Vector3d(5, 0, 0));
            lattice.Nodes.Add(new Vector3d(7, 0, 0));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.2, 0.15, BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Butt));
            var ext = new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true };
            ext.PropertyGroups[1] = ThreeMFPropertyGroup.CreateBaseMaterials(1, new[] {
                new ThreeMFBaseMaterial("A", new Colorb(255, 0, 0, 255)),
                new ThreeMFBaseMaterial("B", new Colorb(0, 0, 255, 200))
            });
            ext.PropertyGroups[2] = ThreeMFPropertyGroup.CreateColorGroup(2, new[] {
                new Colorb(0, 255, 0, 255),
                new Colorb(255, 255, 0, 128)
            });
            ext.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                new ThreeMFMeshWriteExtensions { ObjectPropertyGroupId = 1, ObjectPropertyIndex = 0, TriangleProperties = triProps },
                new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
            };
            using (var ms = new MemoryStream()) {
                var meshes = new List<WriteMesh> { new WriteMesh(mesh, "sphere"), new WriteMesh(null, "lattice") };
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                return ms.ToArray();
            }
        }

        static byte[] Write(string extension, bool binary)
        {
            if (extension == "font")
                return WriteFont();
            if (extension == "3mf-ext")
                return WriteThreeMFExt();
            if (extension.EndsWith("obj-continued"))
                return Encoding.UTF8.GetBytes(System.Text.RegularExpressions.Regex.Replace(
                    Encoding.UTF8.GetString(Write(extension.Replace("-continued", ""), binary)), @"(?m)^((?:v\w?|f) \S+) ", "$1 \\\n"));
            if (extension == "obj-groups-mtl")
                return WriteObjGroupsMtl();
            if (extension == "glb-materials")
                return WriteGltfMaterials(true);
            if (extension == "gltf-materials")
                return WriteGltfMaterials(false);
            if (IsPoly(extension))
                return WritePoly(extension, binary);
            if (extension == "materials-ply")
                return MaterialComplexTests.Written(MaterialComplexTests.TwoTetrahedra(), binary);
            DMesh3 mesh = MeshFormatTestUtil.AttributeSphere(new Vector3d(1, 2, 3));
            if (extension == "xyz-points") {
                DMesh3 plain = new DMesh3();
                foreach (int vid in mesh.VertexIndices()) plain.AppendVertex(mesh.GetVertex(vid));
                mesh = plain;
                extension = "xyz";
            }
            if (extension == "ply-points") {
                // the vertices of the sphere with their normals, no triangles
                DMesh3 points = new DMesh3(true, false, false, false);
                foreach (int vid in mesh.VertexIndices())
                    points.AppendVertex(new NewVertexInfo(mesh.GetVertex(vid), mesh.GetVertexNormal(vid)));
                mesh = points;
                extension = "ply";
            }
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string path = Path.Combine(dir, "mesh." + extension);
                IOWriteResult w = StandardMeshWriter.WriteMesh(path, mesh, MeshFormatTestUtil.AllAttributes(binary));
                Assert.Equal(IOCode.Ok, w.code);
                return File.ReadAllBytes(path);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        public static IEnumerable<object[]> Formats()
        {
            yield return new object[] { "stl", false };
            yield return new object[] { "stl", true };
            yield return new object[] { "3mf", true };
            yield return new object[] { "3mf-ext", true };
            yield return new object[] { "glb", true };
            yield return new object[] { "glb-materials", true };
            yield return new object[] { "gltf", false };
            yield return new object[] { "gltf-materials", false };
            yield return new object[] { "obj", false };
            yield return new object[] { "obj-groups-mtl", false };
            yield return new object[] { "obj-continued", false };
            yield return new object[] { "off", false };
            yield return new object[] { "ply", false };
            yield return new object[] { "ply", true };
            yield return new object[] { "ply-points", false };
            yield return new object[] { "ply-points", true };
            yield return new object[] { "xyz", false };
            yield return new object[] { "xyz-points", false };
            yield return new object[] { "poly-obj", false };
            yield return new object[] { "poly-obj-continued", false };
            yield return new object[] { "poly-ply", false };
            yield return new object[] { "poly-ply", true };
            yield return new object[] { "materials-ply", false };
            yield return new object[] { "materials-ply", true };
        }

        /// <summary>One mutation of the input, described for the failure message.</summary>
        static byte[] Mutate(byte[] input, bool text, Random rand, out string what)
        {
            int n = input.Length;
            if (rand.Next(4) == 0) {
                // a number in the header (the first 512 bytes: counts in PLY, OFF and binary STL headers) replaced
                byte[] r = MutateHeaderNumber(input, rand, out what);
                if (r != null) return r;
            }
            switch (rand.Next(text ? 6 : 5)) {
                case 0: {
                    byte[] r = (byte[])input.Clone();
                    int count = 1 + rand.Next(8);
                    for (int k = 0; k < count; ++k)
                        r[rand.Next(n)] = (byte)rand.Next(256);
                    what = $"{count} random bytes";
                    return r;
                }
                case 1: {
                    int len = rand.Next(n);
                    what = $"truncated to {len}";
                    return input.Take(len).ToArray();
                }
                case 2: {
                    int start = rand.Next(n), len = 1 + rand.Next(Math.Min(4096, n - start));
                    int at = rand.Next(n);
                    what = $"[{start}, +{len}) copied to {at}";
                    return input.Take(at).Concat(input.Skip(start).Take(len)).Concat(input.Skip(at)).ToArray();
                }
                case 3: {
                    // a 32-bit word set to an extreme value (counts, offsets, lengths in binary headers)
                    byte[] r = (byte[])input.Clone();
                    int at = rand.Next(Math.Max(1, n - 4));
                    int[] words = { int.MaxValue, int.MinValue, -1, 0, 0x7FFFFFF, 1 << 30 };
                    int word = words[rand.Next(words.Length)];
                    byte[] b = BitConverter.GetBytes(word);
                    Array.Copy(b, 0, r, at, Math.Min(4, n - at));
                    what = $"int32 {word} at {at}";
                    return r;
                }
                case 4: {
                    int at = rand.Next(n), len = 1 + rand.Next(64);
                    byte[] noise = new byte[len];
                    rand.NextBytes(noise);
                    what = $"{len} random bytes inserted at {at}";
                    return input.Take(at).Concat(noise).Concat(input.Skip(at)).ToArray();
                }
                default: {
                    // text: a number token replaced by an extreme or malformed one
                    string s = Encoding.ASCII.GetString(input);
                    MatchCollection numbers = Regex.Matches(s, @"-?\d+(\.\d+)?(e-?\d+)?");
                    if (numbers.Count == 0) { what = "unchanged"; return input; }
                    Match m = numbers[rand.Next(numbers.Count)];
                    string repl = ExtremeNumbers[rand.Next(ExtremeNumbers.Length)];
                    what = $"number '{m.Value}' at {m.Index} replaced by '{repl}'";
                    return Encoding.ASCII.GetBytes(s.Substring(0, m.Index) + repl + s.Substring(m.Index + m.Length));
                }
            }
        }

        static readonly string[] HeaderNumbers = {
            "2147483647", "2147483648", "-1", "0", "100000000", "400000000", "4294967295", "99999999999", "1e9", "NaN"
        };

        /// <summary>A decimal number in the first 512 bytes (if any) replaced by an extreme count, or null.</summary>
        static byte[] MutateHeaderNumber(byte[] input, Random rand, out string what)
        {
            int headerLength = Math.Min(512, input.Length);
            string header = Encoding.ASCII.GetString(input, 0, headerLength);
            MatchCollection numbers = Regex.Matches(header, @"(?<![\w.])\d+(?![\w.])");
            if (numbers.Count == 0) { what = ""; return null; }
            Match m = numbers[rand.Next(numbers.Count)];
            string repl = HeaderNumbers[rand.Next(HeaderNumbers.Length)];
            what = $"header number '{m.Value}' at {m.Index} replaced by '{repl}'";
            byte[] r = Encoding.ASCII.GetBytes(repl);
            return input.Take(m.Index).Concat(r).Concat(input.Skip(m.Index + m.Length)).ToArray();
        }

        /// <summary>Reads data, returns a failure description or "".</summary>
        static string Check(byte[] data, string extension, bool requireFinite)
        {
            IOReadResult result = default(IOReadResult);
            DMesh3Builder builder = new DMesh3Builder();
            DPolyMesh poly = null;
            MaterialComplex materials = null;
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    // the format reader itself: StandardMeshReader turns every exception into GenericReaderError,
                    // which would hide crashes (with the invariant culture StandardMeshReader sets)
                    System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
                    if (extension == "font")
                        PolygonFont2d.ReadFont(new MemoryStream(data, false));      // (no IOReadResult: it returns or throws)
                    else if (extension.StartsWith("poly-obj"))
                        result = PolyMeshIO.ReadOBJ(new StreamReader(new MemoryStream(data, false), Encoding.UTF8), ReadOptions.Defaults, out poly);
                    else if (extension == "materials-ply")
                        result = MaterialComplexIO.ReadPLY(new BinaryReader(new MemoryStream(data, false)), ReadOptions.Defaults, out materials);
                    else if (extension == "poly-ply")
                        result = PolyMeshIO.ReadPLY(new BinaryReader(new MemoryStream(data, false)), ReadOptions.Defaults, out poly);
                    else {
                        ReadOptions opts = ReadOptions.Defaults;
                        if (extension.EndsWith("-materials"))
                            opts.ReadMaterials = true;
                        result = FormatReader(extension).ReadFile(new MemoryStream(data, false), builder, opts, null);
                    }
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (finished == false)
                return $"no result after {TimeBudget.TotalSeconds} s";
            // readers report bad input with these (StandardMeshReader returns them as GenericReaderError); anything else,
            // eg IndexOutOfRange, NullReference, OutOfMemory, is a crash on the input
            if (thrown != null && ParseErrorTypes.Contains(thrown.GetType()) == false)
                return "threw " + thrown.GetType().Name + ": " + thrown.Message + " at " + string.Join(" < ", (thrown.StackTrace ?? "").Split('\n').Select(l => l.Trim()).Where(l => l.Contains("g3.")).Take(2));
            // a reader may allocate in proportion to the input, not to sizes the input claims (measured on .NET Core
            // only; on net48 the check is compiled out)
            long budget = 64L * 1024 * 1024 + 4000L * data.Length;
            if (allocated > budget)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes of input ({result.code})";
            if (result.code != IOCode.Ok)
                return "";
            if (IsPoly(extension)) {
                if (poly == null) return "Ok without a mesh";
                if (poly.VertexCount > data.Length || poly.FaceCount > data.Length || poly.FaceIndices.Count > data.Length)
                    return $"Ok with {poly.VertexCount} vertices / {poly.FaceCount} faces from {data.Length} bytes";
                PolyMeshReport report = poly.Validate();
                for (int i = 0; i < report.InvalidFaces.Count; ++i)
                    if ((report.Issues[i] & (PolyFaceIssues.TooFewVertices | PolyFaceIssues.IndexOutOfRange)) != 0)
                        return $"Ok with invalid face {report.InvalidFaces[i]}: {report.Issues[i]}";
                if (requireFinite && report.NonFiniteVertices.Count > 0)
                    return "Ok with non-finite coordinates";
                if (poly.FaceOffsets.Count != poly.FaceCount + 1 || poly.FaceOffsets[poly.FaceCount] != poly.FaceIndices.Count)
                    return "inconsistent face offsets";
            }
            if (extension == "materials-ply") {
                if (materials == null) return "Ok without a complex";
                if (materials.Mesh.VertexCount > data.Length || materials.Mesh.TriangleCount > data.Length)
                    return $"Ok with {materials.Mesh.VertexCount} vertices / {materials.Mesh.TriangleCount} triangles from {data.Length} bytes";
                foreach (int t in materials.Mesh.TriangleIndices())
                    if (materials.Materials[t].b < 0 || materials.Materials[t].a <= materials.Materials[t].b) return "Ok with invalid materials at triangle " + t;
                if (requireFinite && materials.Mesh.Vertices().Any(v => !v.IsFinite)) return "Ok with non-finite coordinates";
            }
            foreach (DMesh3 mesh in builder.Meshes) {
                if (mesh.VertexCount > data.Length || mesh.TriangleCount > data.Length)
                    return $"Ok with {mesh.VertexCount} vertices / {mesh.TriangleCount} triangles from {data.Length} bytes";
                string problem = StructureProblem(mesh);
                if (problem != "")
                    return "Ok with an invalid mesh: " + problem;
                if (requireFinite && mesh.Vertices().All(v => v.IsFinite) == false)
                    return "Ok with non-finite coordinates";
            }
            if (extension.EndsWith("-materials")) {
                foreach (GenericMaterial gm in builder.Materials) {
                    if (gm is PbrMaterial pm) {
                        if (!MathUtil.IsFinite(pm.BaseColorFactor.x) || !MathUtil.IsFinite(pm.BaseColorFactor.y) ||
                            !MathUtil.IsFinite(pm.BaseColorFactor.z) || !MathUtil.IsFinite(pm.BaseColorFactor.w) ||
                            pm.BaseColorFactor.x < 0f || pm.BaseColorFactor.x > 1f ||
                            pm.BaseColorFactor.y < 0f || pm.BaseColorFactor.y > 1f ||
                            pm.BaseColorFactor.z < 0f || pm.BaseColorFactor.z > 1f ||
                            pm.BaseColorFactor.w < 0f || pm.BaseColorFactor.w > 1f)
                            return "Ok with invalid PbrMaterial.BaseColorFactor";
                        if (!MathUtil.IsFinite(pm.MetallicFactor) || pm.MetallicFactor < 0f || pm.MetallicFactor > 1f)
                            return "Ok with invalid PbrMaterial.MetallicFactor";
                        if (!MathUtil.IsFinite(pm.RoughnessFactor) || pm.RoughnessFactor < 0f || pm.RoughnessFactor > 1f)
                            return "Ok with invalid PbrMaterial.RoughnessFactor";
                        if (!MathUtil.IsFinite(pm.EmissiveFactor.x) || !MathUtil.IsFinite(pm.EmissiveFactor.y) || !MathUtil.IsFinite(pm.EmissiveFactor.z) ||
                            pm.EmissiveFactor.x < 0f || pm.EmissiveFactor.x > 1f ||
                            pm.EmissiveFactor.y < 0f || pm.EmissiveFactor.y > 1f ||
                            pm.EmissiveFactor.z < 0f || pm.EmissiveFactor.z > 1f)
                            return "Ok with invalid PbrMaterial.EmissiveFactor";
                        if (!MathUtil.IsFinite(pm.AlphaCutoff) || pm.AlphaCutoff < 0f)
                            return "Ok with invalid PbrMaterial.AlphaCutoff";
                    }
                }
                foreach (int mid in builder.MaterialAssignment) {
                    if (mid < -1 || mid >= builder.Materials.Count)
                        return $"Ok with out-of-range MaterialAssignment {mid} (materials={builder.Materials.Count})";
                }
            }
            return "";
        }

        /// <summary>
        /// The invariants of the DMesh3 data structure that later operations rely on. Unlike DMesh3.CheckValidity, it
        /// allows inconsistently oriented neighbors, which DMesh3 stores (and a file may contain).
        /// </summary>
        static string StructureProblem(DMesh3 mesh)
        {
            int nv = mesh.MaxVertexID;
            if (mesh.VerticesBuffer.size != 3 * nv) return "vertex buffer size";
            if (mesh.HasVertexNormals && mesh.NormalsBuffer.size != 3 * nv) return "normal buffer size";
            if (mesh.HasVertexColors && mesh.ColorsBuffer.size != 3 * nv) return "color buffer size";
            if (mesh.HasVertexUVs && mesh.UVBuffer.size != 2 * nv) return "uv buffer size";
            if (mesh.HasTriangleGroups && mesh.GroupsBuffer.size != mesh.MaxTriangleID) return "group buffer size";
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                if (!mesh.IsVertex(tv.a) || !mesh.IsVertex(tv.b) || !mesh.IsVertex(tv.c)) return $"triangle {t}: missing vertex";
                if (tv.a == tv.b || tv.b == tv.c || tv.a == tv.c) return $"triangle {t}: repeated vertex";
                Index3i te = mesh.GetTriEdges(t);
                for (int j = 0; j < 3; ++j) {
                    if (!mesh.IsEdge(te[j])) return $"triangle {t}: missing edge";
                    Index2i ev = mesh.GetEdgeV(te[j]), et = mesh.GetEdgeT(te[j]);
                    if (!IndexUtil.same_pair_unordered(tv[j], tv[(j + 1) % 3], ev.a, ev.b)) return $"triangle {t}: edge {te[j]} has other vertices";
                    if (et.a != t && et.b != t) return $"triangle {t}: edge {te[j]} does not reference it";
                }
            }
            foreach (int e in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(e);
                if (!mesh.IsTriangle(et.a) || (et.b != DMesh3.InvalidID && !mesh.IsTriangle(et.b))) return $"edge {e}: missing triangle";
            }
            return "";
        }

        static void AssertMutatedFilesReadSafely(string extension, bool binary, bool requireFinite)
        {
            byte[] valid = Write(extension, binary);
            Assert.Equal("", Check(valid, extension, requireFinite));
            bool text = binary == false;
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                // (string.GetHashCode is randomized per process: the seed must be reproducible)
                var rand = new Random(seed * 7919 + extension.Sum(c => (int)c) + (binary ? 1 : 0));
                string what;
                byte[] data = Mutate(valid, text, rand, out what);
                string failure = Check(data, extension, requireFinite);
                if (failure != "") {
                    string name = $"{extension}{(binary ? " binary" : "")} seed {seed}";
                    // G3_MINIMIZE=1: the smallest input with the same failure (Harness/FailureMinimizer.cs; not for hangs,
                    // whose reads keep running)
                    if (FailureMinimizer.Enabled && failure.StartsWith("no result") == false)
                        failure += "\n  " + FailureMinimizer.BytesReport(name, extension, data, failure, d => Check(d, extension, requireFinite), text);
                    failures.Add($"{name} ({what}): {failure}");
                }
                // a read that timed out keeps running (it cannot be cancelled): stop before more of them pile up
                if (failure.StartsWith("no result"))
                    break;
            }
            // (replay a seed on the same target framework: the input comes from our writers, and eg the 3MF deflate
            // output differs between net48 and net10)
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [MemberData(nameof(Formats))]
        public void MutatedFiles_ReadSafely(string extension, bool binary) => AssertMutatedFilesReadSafely(extension, binary, false);

        // .g3mesh (#130: the reader used to trust the stored buffers and sizes)
        [Fact]
        public void MutatedFiles_ReadSafely_G3Mesh() => AssertMutatedFilesReadSafely("g3mesh", true, false);

        // .font (#1615: the reader allocated from the character name length and the polygon count of the file)
        [Fact]
        public void MutatedFiles_ReadSafely_Font() => AssertMutatedFilesReadSafely("font", true, false);

        // a result reported as Ok has finite coordinates (ReadOptions.AllowNonFiniteCoordinates is false by default)
        [Theory]
        [MemberData(nameof(Formats))]
        public void MutatedFiles_OkMeansFiniteCoordinates(string extension, bool binary) => AssertMutatedFilesReadSafely(extension, binary, true);

        // .g3mesh: an Ok result has finite coordinates (the reader rejects a stored NaN or infinity)
        [Fact]
        public void MutatedFiles_OkMeansFiniteCoordinates_G3Mesh() => AssertMutatedFilesReadSafely("g3mesh", true, true);

        static string CheckWithLimits(byte[] data, string extension)
        {
            var limits = new MeshReadLimits {
                MaxFileBytes = Math.Max(64L, data.Length + 64L),
                MaxDecompressedBytes = 4L * 1024 * 1024,
                MaxEntries = 128,
                MaxVertices = 100_000,
                MaxTriangles = 200_000,
                MaxElements = 300_000
            };
            var opts = new ReadOptions { Limits = limits };
            var builder = new DMesh3Builder();
            IOReadResult result = default(IOReadResult);
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
                    System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
                    result = FormatReader(extension).ReadFile(new MemoryStream(data, false), builder, opts, null);
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return $"no result after {TimeBudget.TotalSeconds} s";
            if (thrown != null && ParseErrorTypes.Contains(thrown.GetType()) == false)
                return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (result.code == IOCode.Ok) {
                if (limits.LimitExceeded || limits.Cancelled)
                    return "Ok result with LimitExceeded or Cancelled set";
                foreach (DMesh3 mesh in builder.Meshes) {
                    if (mesh.VertexCount > limits.MaxVertices || mesh.TriangleCount > limits.MaxTriangles)
                        return $"Ok mesh exceeded limits ({mesh.VertexCount}v, {mesh.TriangleCount}t)";
                    string problem = StructureProblem(mesh);
                    if (problem != "") return "Ok with invalid mesh: " + problem;
                    if (mesh.Vertices().All(v => v.IsFinite) == false) return "Ok with non-finite coordinates";
                }
            } else if (limits.LimitExceeded && string.IsNullOrEmpty(result.message)) {
                return "LimitExceeded without message";
            }
            return "";
        }

        [Theory]
        [InlineData("obj", false)]
        [InlineData("stl", false)]
        [InlineData("stl", true)]
        [InlineData("off", false)]
        [InlineData("ply", false)]
        [InlineData("ply", true)]
        [InlineData("xyz", false)]
        [InlineData("3mf", true)]
        [InlineData("glb", true)]
        [InlineData("gltf", false)]
        [InlineData("g3mesh", true)]
        public void MutatedFiles_ReadSafely_WithLimits(string extension, bool binary)
        {
            byte[] valid = Write(extension, binary);
            Assert.Equal("", CheckWithLimits(valid, extension));
            bool text = binary == false;
            var failures = new List<string>();
            int cases = Math.Max(1, CasesPerFormat / 3);
            for (int seed = 0; seed < cases; ++seed) {
                var rand = new Random(seed * 7919 + extension.Sum(c => (int)c) + (binary ? 3 : 0) + 991);
                byte[] data = Mutate(valid, text, rand, out string what);
                string failure = CheckWithLimits(data, extension);
                if (failure != "")
                    failures.Add($"{extension}{(binary ? " binary" : "")} limits seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result"))
                    break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [InlineData("obj", false)]
        [InlineData("stl", false)]
        [InlineData("stl", true)]
        [InlineData("off", false)]
        [InlineData("ply", false)]
        [InlineData("ply", true)]
        [InlineData("xyz", false)]
        [InlineData("3mf", true)]
        [InlineData("glb", true)]
        [InlineData("gltf", false)]
        [InlineData("g3mesh", true)]
        public void MutatedFiles_ReadSafely_ViaStandardMeshReader_WithTightMaxFileBytes(string extension, bool binary)
        {
            byte[] valid = Write(extension, binary);
            bool text = binary == false;
            var failures = new List<string>();
            int cases = Math.Max(1, CasesPerFormat / 4);
            for (int seed = 0; seed < cases; ++seed) {
                var rand = new Random(seed * 7919 + extension.Sum(c => (int)c) + (binary ? 5 : 0) + 1423);
                byte[] data = Mutate(valid, text, rand, out string what);
                long tightCap = Math.Max(1L, data.Length > 2 ? data.Length / 2 : 1L);
                var limits = new MeshReadLimits {
                    MaxFileBytes = (seed % 2 == 0) ? tightCap : Math.Max(64L, data.Length + 64L),
                    MaxDecompressedBytes = 4L * 1024 * 1024,
                    MaxEntries = 128,
                    MaxVertices = 100_000,
                    MaxTriangles = 200_000,
                    MaxElements = 300_000
                };
                var opts = new ReadOptions { Limits = limits };
                var builder = new DMesh3Builder();
                var smr = new StandardMeshReader { MeshBuilder = builder };
                IOReadResult result = default(IOReadResult);
                Exception thrown = null;
                bool finished = Timed.Finishes(() => {
                    try {
                        result = smr.Read(new MemoryStream(data, false), extension, opts);
                    } catch (Exception e) {
                        thrown = e;
                    }
                }, TimeBudget);
                if (!finished) {
                    failures.Add($"{extension}{(binary ? " binary" : "")} smr-tight seed {seed} ({what}): no result");
                    break;
                }
                if (thrown != null)
                    failures.Add($"{extension}{(binary ? " binary" : "")} smr-tight seed {seed} ({what}): threw {thrown.GetType().Name}: {thrown.Message}");
                else if (data.Length > limits.MaxFileBytes && (result.code == IOCode.Ok || !limits.LimitExceeded || (result.message ?? "").IndexOf("MaxFileBytes", StringComparison.Ordinal) < 0))
                    failures.Add($"{extension}{(binary ? " binary" : "")} smr-tight seed {seed} ({what}): failed to reject MaxFileBytes ({result.code}, {result.message})");
                else if (result.code == IOCode.Ok && (limits.LimitExceeded || limits.Cancelled))
                    failures.Add($"{extension}{(binary ? " binary" : "")} smr-tight seed {seed} ({what}): Ok with LimitExceeded/Cancelled set");
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Fact]
        public void MutatedFiles_ReadSafely_ThreeMFExt_AllOptionsEnabled()
        {
            byte[] valid = WriteThreeMFExt();
            Assert.Equal("", CheckThreeMFExtAllOptions(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + 9341);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckThreeMFExtAllOptions(data);
                if (failure != "")
                    failures.Add($"3mf-ext-allopts seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result"))
                    break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        static string CheckThreeMFExtAllOptions(byte[] data)
        {
            IOReadResult result = default(IOReadResult);
            DMesh3Builder builder = new DMesh3Builder();
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
                    var reader = new ThreeMFReader {
                        ApplyTriangleSetsToGroups = true,
                        TransferColorsToVertices = true,
                        TessellateBeamLattices = true
                    };
                    result = reader.Read(new MemoryStream(data, false), ReadOptions.Defaults, builder);
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished)
                return $"no result after {TimeBudget.TotalSeconds} s";
            if (thrown != null && ParseErrorTypes.Contains(thrown.GetType()) == false)
                return "threw " + thrown.GetType().Name + ": " + thrown.Message + " at " + string.Join(" < ", (thrown.StackTrace ?? "").Split('\n').Select(l => l.Trim()).Where(l => l.Contains("g3.")).Take(2));
            long budget = 64L * 1024 * 1024 + 4000L * data.Length;
            if (allocated > budget)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes of input ({result.code})";
            if (result.code != IOCode.Ok)
                return "";
            foreach (DMesh3 mesh in builder.Meshes) {
                if (mesh.VertexCount > data.Length || mesh.TriangleCount > data.Length)
                    return $"Ok with {mesh.VertexCount} vertices / {mesh.TriangleCount} triangles from {data.Length} bytes";
                string problem = StructureProblem(mesh);
                if (problem != "")
                    return "Ok with an invalid mesh: " + problem;
                if (mesh.Vertices().All(v => v.IsFinite) == false)
                    return "Ok with non-finite coordinates";
            }
            return "";
        }

        // ---- Triangle's .node / .poly / .ele (g3cli TrianglePolyFormat, also used by Meshing2Benchmark): text, read from strings ----

        static string ValidTriangleFile(string kind)
        {
            var input = new ConstrainedMesh2Input();
            double[] xy = { 0, 0, 2, 0, 2, 1, 1, 1, 1, 2, 0, 2, 0.25, 0.25, 0.75, 0.25, 0.75, 0.75, 0.25, 0.75 };
            for (int i = 0; i < xy.Length; i += 2) input.Points.Add(new Vector2d(xy[i], xy[i + 1]));
            input.Heights = input.Points.Select(p => p.x + 2 * p.y).ToList();
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }, false, 5));
            for (int i = 6; i < 10; ++i) input.Segments.Add(new Mesh2Segment(i, i == 9 ? 6 : i + 1, 9));
            input.HoleSeeds.Add(new Vector2d(0.5, 0.5));
            input.Regions.Add(Mesh2Region.BySeed(new Vector2d(1.5, 0.5), 3, 0.01));
            switch (kind) {
                case "poly": return g3cli.TrianglePolyFormat.WritePolyOfInput(input);
                case "node": return g3cli.TrianglePolyFormat.WriteNode(input.Points, input.Heights, new[] { (0, 1, 5), (6, 7, 9) });
                default: return g3cli.TrianglePolyFormat.WriteEle(new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(3, 4, 5), new Index3i(0, 3, 5) }, new[] { 1, 1, 2, 2 });
            }
        }

        /// <summary>"" if the reader returned within the budget, with a result bounded by the input or a FormatException; else the problem.</summary>
        static string CheckTriangleFile(string kind, string text)
        {
            Exception error = null; int items = 0;
            // (a thread of its own, not Task.Run: with Task.Run the budget also counts the wait for a thread-pool thread, which
            // starves while other test classes keep the pool busy, see Timed)
            bool finished = Timed.Finishes(() => {
                try {
                    if (kind == "poly") {
                        var r = g3cli.TrianglePolyFormat.ReadPoly(text, null, true, out _);
                        items = r.Points.Count + r.Segments.Count + r.HoleSeeds.Count + r.Regions.Count + r.Rings.Sum(g => g.Vertices.Length);
                        if (r.Rings.Any(g => g.Vertices.Any(v => v < 0 || v >= r.Points.Count))) error = new Exception("a ring index out of range");
                        if (r.Points.Any(p => double.IsNaN(p.x) || double.IsInfinity(p.x) || double.IsNaN(p.y) || double.IsInfinity(p.y))) error = new Exception("a non-finite point was accepted");
                        if (r.Segments.Any(s => s.A < 0 || s.B < 0 || s.A >= r.Points.Count || s.B >= r.Points.Count)) error = new Exception("a segment index out of range was accepted");
                    } else if (kind == "node") {
                        items = g3cli.TrianglePolyFormat.ReadNode(text, true, out _).Points.Count;
                    } else {
                        var t = g3cli.TrianglePolyFormat.ReadEle(text, 6, 0, out _);
                        items = t.Count;
                        if (t.Any(x => x.a < 0 || x.b < 0 || x.c < 0 || x.a >= 6 || x.b >= 6 || x.c >= 6)) error = new Exception("a corner out of range was accepted");
                    }
                } catch (FormatException) {
                } catch (Exception e) {
                    error = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            if (error != null) return error.GetType().Name + ": " + error.Message;
            // the result is bounded by the input (rings repeat point indices: at most the segments' end points)
            // (each item takes at least two characters: a number and a separator; rings repeat segment end points)
            if (items > text.Length + 16) return items + " items from " + text.Length + " bytes";
            return "";
        }

        [Theory]
        [InlineData("poly")]
        [InlineData("node")]
        [InlineData("ele")]
        public void MutatedTriangleFiles_ReadSafely(string kind)
        {
            string valid = ValidTriangleFile(kind);
            Assert.Equal("", CheckTriangleFile(kind, valid));
            if (kind == "poly") {
                // the valid file is meaningful: its segments give the L's ring (the hole loop gives a second)
                g3cli.TrianglePolyFormat.ReadPoly(valid, null, false, out var info);
                Assert.Equal(2, info.Loops);
            }
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + kind.Sum(c => (int)c) + 17);
                byte[] data = Mutate(Encoding.ASCII.GetBytes(valid), true, rand, out string what);
                string failure = CheckTriangleFile(kind, Encoding.ASCII.GetString(data));
                if (failure != "") failures.Add($"{kind} seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        // ---- the Boolean certificate (CertificateFile, step B of the certifying-Booleans study) ----

        /// <summary>
        /// Mutated certificate bytes (the same mutations as the mesh formats): reading them never throws, never hangs and
        /// never allocates more than a few times the input; the stand-alone checker answers with a reason or accepts.
        /// </summary>
        [Fact]
        public void MutatedCertificates_ReadSafely()
        {
            var a = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
            var b = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(b, new Vector3d(0.5, 0.25, 0.125));
            BooleanCertificate cert = BooleanCertificate.Run(a, b, ExactMeshBoolean.Operations.Union, out ExactMeshBoolean eb, x => x.RegionClipping = false);   // (the file format has no regions)
            byte[] valid = CertificateFile.Write(cert);
            var inputs = new List<DMesh3> { a, b };
            Assert.Equal("", CertificateFile.Check(valid, inputs, eb.Result));
            var failures = new List<string>();
            // (a check takes about 30 ms: a third of the cases of a mesh format keep the test under 5 s)
            for (int seed = 0; seed < Math.Max(1, CasesPerFormat / 3); ++seed) {
                var rand = new Random(seed * 7919 + 4242);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = "";
                long allocated = 0;
                bool finished = Timed.Finishes(() => {
                    try {
#if NETCOREAPP
                        long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                        // (Read itself: only FormatException is a refusal; Check would hide any other exception)
                        try { CertificateFile.Read(data, inputs, eb.Result); } catch (FormatException) { }
#if NETCOREAPP
                        // (the reader's allocation, not the checker's: a valid file with large integers costs the checker more)
                        allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                        CertificateFile.Check(data, inputs, eb.Result);
                    }
                    catch (Exception e) { failure = e.GetType().Name + ": " + e.Message; }
                }, TimeBudget);
                if (finished == false) failure = "no result in the time budget";
                else if (failure == "" && allocated > 200L * valid.Length + 4_000_000) failure = $"{allocated} bytes allocated for {data.Length} bytes";
                if (failure != "") failures.Add($"seed {seed} ({what}): {failure}");
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        // ---- material files (OBJReader.ReadMaterials, the .mtl next to an OBJ) ----

        const string ValidMtl =
            "# material library\nnewmtl red\nKa 0.1 0.1 0.1\nKd 0.8 0.1 0.05\nKs 0.5 0.5 0.5\nKe 0 0 0\nTf 1 1 1\n" +
            "d 0.75\nNs 96.078431\nNi 1.45\nsharpness 60\nillum 2\nmap_Kd tex/red.png\n\n" +
            "newmtl blue\nKd 0.05 0.1 0.8\nTr 0.25\nillum 1\nmap_Ka a.png\nmap_Ks s.png\n";

        const string MtlObj = "mtllib m.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\nusemtl red\nf 1 2 3\nusemtl blue\nf 2 4 3\n";

        /// <summary>
        /// The .mtl bytes read through an OBJ that uses the materials "red" and "blue", once with ReadMaterials directly (its
        /// code) and once through the OBJ reader (the materials the builder gets). "" = fine, else the failure. The valid file's
        /// values are asserted by the caller.
        /// </summary>
        static string CheckMaterialFile(byte[] data, List<GenericMaterial> materials, out IOReadResult code)
        {
            code = default(IOReadResult);
            string dir = Path.Combine(Path.GetTempPath(), "g3mtl_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            string failure = "";
            try {
                string path = Path.Combine(dir, "m.mtl");
                File.WriteAllBytes(path, data);
                Exception thrown = null;
                IOReadResult direct = default(IOReadResult), viaObj = default(IOReadResult);
                var builder = new DMesh3Builder();
                bool finished = Timed.Finishes(() => {
                    var saved = System.Threading.Thread.CurrentThread.CurrentCulture;
                    try {
                        System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
                        direct = new OBJReader().ReadMaterials(path);
                        var reader = new OBJReader();
                        reader.MTLFileSearchPaths.Add(dir);
                        ReadOptions options = ReadOptions.Defaults;
                        options.ReadMaterials = true;
                        viaObj = reader.Read(new StringReader(MtlObj), options, builder);
                    } catch (Exception e) { thrown = e; }
                    finally { System.Threading.Thread.CurrentThread.CurrentCulture = saved; }
                }, TimeBudget);
                if (finished == false) { failure = "no result"; }
                else if (thrown != null) failure = "threw " + thrown.GetType().Name + ": " + thrown.Message;
                else if (viaObj.code != IOCode.Ok) failure = "the OBJ read gave " + viaObj.code + ": " + viaObj.message;
                // (every line that does not parse is skipped, so the file reads Ok; an empty file cannot be opened)
                else if (direct.code != IOCode.Ok && !(direct.code == IOCode.FileAccessError && data.Length == 0)) failure = "ReadMaterials gave " + direct.code;
                else if (builder.Materials.Count > Math.Max(2, data.Length)) failure = builder.Materials.Count + " materials from " + data.Length + " bytes";
                else {
                    foreach (OBJMaterial m in builder.Materials)
                        foreach (Vector3f c in new[] { m.Ka, m.Kd, m.Ks, m.Ke, m.Tf })
                            if (float.IsInfinity(c.x) || float.IsInfinity(c.y) || float.IsInfinity(c.z))
                                failure = "an infinite color in material " + m.name;
                    materials.AddRange(builder.Materials);
                }
                code = direct;
            } finally {
                // (a worker that timed out may still hold the file open on Windows: that must not hide the failure)
                try { Directory.Delete(dir, true); } catch (IOException) { } catch (UnauthorizedAccessException) { }
            }
            return failure;
        }

        [Fact]
        public void ValidMaterialFile_ReadsItsValues()
        {
            var materials = new List<GenericMaterial>();
            Assert.Equal("", CheckMaterialFile(Encoding.ASCII.GetBytes(ValidMtl), materials, out IOReadResult code));
            Assert.Equal(IOCode.Ok, code.code);
            Assert.Equal(2, materials.Count);
            OBJMaterial red = materials.OfType<OBJMaterial>().Single(m => m.name == "red"), blue = materials.OfType<OBJMaterial>().Single(m => m.name == "blue");
            Assert.Equal(new Vector3f(0.8f, 0.1f, 0.05f), red.Kd);
            Assert.Equal(new Vector3f(0.1f, 0.1f, 0.1f), red.Ka);
            Assert.Equal(0.75f, red.d);
            Assert.Equal(96.078431f, red.Ns);
            Assert.Equal(2, red.illum);
            Assert.Equal("tex/red.png", red.map_Kd);
            Assert.Equal(new Vector3f(0.05f, 0.1f, 0.8f), blue.Kd);
            Assert.Equal(0.75f, blue.Alpha);        // Tr 0.25
            Assert.Equal("a.png", blue.map_Ka);
        }

        [Fact]
        public void MutatedMaterialFiles_ReadSafely()
        {
            byte[] valid = Encoding.ASCII.GetBytes(ValidMtl);
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + 31337);
                byte[] data = Mutate(valid, true, rand, out string what);
                string failure = CheckMaterialFile(data, new List<GenericMaterial>(), out IOReadResult code);
                if (failure != "") failures.Add($"mtl seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        // ---- height grids (HeightGridReader: XYZ and ESRI ASCII), text read from strings ----

        static string ValidHeightGridFile(string kind)
        {
            var g = new HeightGrid(new double[12 * 9], 12, 9, 350000.5, 5600000.25, 0.5);
            for (int j = 0; j < g.NY; ++j)
                for (int i = 0; i < g.NX; ++i)
                    g[i, j] = 100 + 0.25 * i - 0.5 * j + (i * 7 + j * 3) % 5;
            g[4, 4] = double.NaN;
            var sw = new StringWriter(System.Globalization.CultureInfo.InvariantCulture);
            if (kind == "xyz") HeightGridWriter.WriteXyz(sw, g); else HeightGridWriter.WriteEsriAscii(sw, g);
            return sw.ToString();
        }

        /// <summary>"" if the reader returned within the budget without throwing, and an Ok result is a valid grid bounded by the input; else the problem.</summary>
        static string CheckHeightGridFile(string kind, string text)
        {
            HeightGridReadResult r = default(HeightGridReadResult);
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    var reader = new StringReader(text);
                    r = kind == "xyz" ? HeightGridReader.ReadXyz(reader) : HeightGridReader.ReadEsriAscii(reader);
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            // the readers report bad input by status: any exception is a crash on the input
            if (thrown != null) return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (allocated > 64L * 1024 * 1024 + 4000L * text.Length)
                return $"allocated {allocated / (1024 * 1024)} MB for {text.Length} characters ({r.Status})";
            if (r.Status == HeightGridStatus.Ok) {
                HeightGrid g = r.Grid;
                if (g == null || g.Z == null || g.Z.Length != (long)g.NX * g.NY || g.NX < 1 || g.NY < 1) return "Ok with an inconsistent grid";
                if (!(g.CellSize > 0) || double.IsInfinity(g.CellSize) || double.IsNaN(g.X0) || double.IsInfinity(g.X0) || double.IsNaN(g.Y0) || double.IsInfinity(g.Y0)) return "Ok with a non-finite origin or cell size";
                if (g.Z.Any(double.IsInfinity)) return "Ok with an infinite height";
                if (g.Z.Length > Math.Max(1024, 64L * text.Length)) return $"Ok with {g.Z.Length} nodes from {text.Length} characters";
            } else if (r.Grid != null || r.Message == null) {
                return "a failure " + r.Status + " with a grid or without a message";
            }
            return "";
        }

        [Theory]
        [InlineData("xyz")]
        [InlineData("esri")]
        public void MutatedHeightGridFiles_ReadSafely(string kind)
        {
            string valid = ValidHeightGridFile(kind);
            Assert.Equal("", CheckHeightGridFile(kind, valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + kind.Sum(c => (int)c) + 29);
                byte[] data = Mutate(Encoding.ASCII.GetBytes(valid), true, rand, out string what);
                string failure = CheckHeightGridFile(kind, Encoding.ASCII.GetString(data));
                if (failure != "") failures.Add($"{kind} seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        static string CheckGeoTiffFile(byte[] data)
        {
            HeightGridReadResult r = default(HeightGridReadResult);
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    r = HeightGridReader.ReadGeoTiff(data);
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            if (thrown != null) return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (allocated > 64L * 1024 * 1024 + 4000L * data.Length)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes ({r.Status})";
            if (r.Status == HeightGridStatus.Ok) {
                HeightGrid g = r.Grid;
                if (g == null || g.Z == null || g.Z.Length != (long)g.NX * g.NY || g.NX < 1 || g.NY < 1) return "Ok with an inconsistent grid";
                if (!(g.CellSize > 0) || double.IsInfinity(g.CellSize) || double.IsNaN(g.X0) || double.IsInfinity(g.X0) || double.IsNaN(g.Y0) || double.IsInfinity(g.Y0)) return "Ok with a non-finite origin or cell size";
                if (g.Z.Any(double.IsInfinity)) return "Ok with an infinite height";
            } else if (r.Grid != null || r.Message == null) {
                return "a failure " + r.Status + " with a grid or without a message";
            }
            return "";
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        public void MutatedGeoTiffFiles_ReadSafely(bool compressed, bool tiled)
        {
            byte[] valid = GeoTiffReaderTests.BuildSampleGeoTiff(compressed, tiled);
            Assert.Equal("", CheckGeoTiffFile(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + (compressed ? 101 : 0) + (tiled ? 211 : 0) + 53);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckGeoTiffFile(data);
                if (failure != "") failures.Add($"geotiff(comp={compressed},tiled={tiled}) seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MutatedLzwGeoTiffFiles_ReadSafely(bool tiled)
        {
            byte[] valid = GeoTiffReaderTests.BuildSampleGeoTiff(true, tiled, 5);
            Assert.Equal("", CheckGeoTiffFile(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 6271 + (tiled ? 211 : 0) + 977);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckGeoTiffFile(data);
                if (failure != "") failures.Add($"geotiff-lzw(tiled={tiled}) seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [InlineData(false, 5)]
        [InlineData(true, 5)]
        [InlineData(true, 8)]
        public void MutatedPredictor3GeoTiffFiles_ReadSafely(bool tiled, ushort compression)
        {
            int nx = 12, ny = 9;
            double[] vals = GeoTiffReaderTests.NorthFirstGrid(nx, ny, (r, c) => 100.0 + 0.5 * c - 0.25 * r);
            vals[3 * nx + 5] = double.NaN;
            byte[] valid = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: 32, sampleFormat: 3, compression: compression, predictor: 3,
                rowsPerStrip: tiled ? 0 : 4, tileW: tiled ? 5 : 0, tileH: tiled ? 4 : 0,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 500000.0, 5600000.0, 0.0 });
            Assert.Equal(HeightGridStatus.Ok, HeightGridReader.ReadGeoTiff(valid).Status);
            Assert.Equal("", CheckGeoTiffFile(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7331 + (tiled ? 223 : 0) + compression * 37 + 19);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckGeoTiffFile(data);
                if (failure != "") failures.Add($"geotiff-pred3(tiled={tiled},comp={compression}) seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        static string CheckTetMeshFile(byte[] data, gs.TetMeshWriter.Format format)
        {
            gs.TetMeshReadResult r = default(gs.TetMeshReadResult);
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    r = gs.TetMeshReader.Read(data, format);
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            if (thrown != null) return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (allocated > 64L * 1024 * 1024 + 4000L * data.Length)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes ({r.Status})";
            if (r.Status == gs.TetMeshReadStatus.Ok) {
                if (r.Mesh == null || r.TetRefs == null || r.BoundaryRefs == null) return "Ok with null mesh/refs";
                int nv = r.Mesh.Vertices.Count;
                if (r.Mesh.Tets.Count != r.TetRefs.Length || r.Mesh.BoundaryTriangles.Count != r.BoundaryRefs.Length)
                    return "Ok with mismatched ref array lengths";
                foreach (Vector3d v in r.Mesh.Vertices)
                    if (!v.IsFinite) return "Ok with non-finite vertex";
                foreach (Index4i t in r.Mesh.Tets)
                    if (t.a < 0 || t.b < 0 || t.c < 0 || t.d < 0 || t.a >= nv || t.b >= nv || t.c >= nv || t.d >= nv)
                        return "Ok with out-of-range tet index";
                foreach (Index3i f in r.Mesh.BoundaryTriangles)
                    if (f.a < 0 || f.b < 0 || f.c < 0 || f.a >= nv || f.b >= nv || f.c >= nv)
                        return "Ok with out-of-range boundary triangle index";
            } else if (r.Mesh != null || r.Message == null) {
                return "a failure " + r.Status + " with a mesh or without a message";
            }
            return "";
        }

        [Theory]
        [InlineData(gs.TetMeshWriter.Format.Medit)]
        [InlineData(gs.TetMeshWriter.Format.Msh22)]
        [InlineData(gs.TetMeshWriter.Format.Msh41)]
        [InlineData(gs.TetMeshWriter.Format.Vtk)]
        public void MutatedTetMeshFiles_ReadSafely(gs.TetMeshWriter.Format format)
        {
            TetMesh3 mesh = TetMeshReaderTests.MakeSampleTetMesh(out gs.TetMeshMarkers markers);
            var sw = new StringWriter();
            gs.TetMeshWriter.Write(sw, mesh, markers, format);
            byte[] valid = Encoding.UTF8.GetBytes(sw.ToString());
            Assert.Equal("", CheckTetMeshFile(valid, format));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + (int)format * 173 + 41);
                byte[] data = Mutate(valid, true, rand, out string what);
                string failure = CheckTetMeshFile(data, format);
                if (failure != "") failures.Add($"tet({format}) seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [InlineData("meshio-vtk42")]
        [InlineData("meshio-vtk51")]
        [InlineData("vtk-all-sections")]
        [InlineData("msh41-partitioned")]
        public void MutatedRealWorldTetFiles_ReadSafely(string variant)
        {
            string text = variant == "meshio-vtk51" ? TetMeshReaderTests.MakeVtk51OffsetsConnectivity()
                : variant == "vtk-all-sections" ? TetMeshReaderLossTests.MakeVtkWithAllSections()
                : variant == "msh41-partitioned" ? TetMeshReaderLossTests.MakePartitionedMsh41()
                : TetMeshReaderTests.MakeMeshioStyleVtk42();
            gs.TetMeshWriter.Format format = variant == "msh41-partitioned" ? gs.TetMeshWriter.Format.Msh41 : gs.TetMeshWriter.Format.Vtk;
            byte[] valid = Encoding.UTF8.GetBytes(text);
            Assert.Equal("", CheckTetMeshFile(valid, format));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + variant.Length * 313 + 7);
                byte[] data = Mutate(valid, true, rand, out string what);
                string failure = CheckTetMeshFile(data, format);
                if (failure != "") failures.Add($"{variant} seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        [Theory]
        [InlineData(false, false, true, true)]
        [InlineData(true, false, true, false)]
        [InlineData(false, true, false, true)]
        [InlineData(true, true, false, false)]
        public void MutatedWriterGeoTiffFiles_ReadSafely(bool deflate, bool tiled, bool float64, bool littleEndian)
        {
            HeightGrid grid = GeoTiffWriterTests.MakeSampleGrid(18, 14, 10.0, 20.0, 0.5, true);
            var opts = new GeoTiffWriteOptions {
                SampleType = float64 ? GeoTiffSampleType.Float64 : GeoTiffSampleType.Float32,
                Compression = deflate ? GeoTiffCompression.Deflate : GeoTiffCompression.None,
                Tiled = tiled,
                TileSize = 16,
                LittleEndian = littleEndian
            };
            Assert.True(GeoTiffWriter.ToBytes(grid, opts, out byte[] valid).Ok);
            Assert.Equal("", CheckGeoTiffFile(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + (deflate ? 13 : 0) + (tiled ? 37 : 0) + (float64 ? 71 : 0) + (littleEndian ? 97 : 0));
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckGeoTiffFile(data);
                if (failure != "") failures.Add($"geotiff-writer seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

        // ---- uncompressed LAS point clouds (LasReader) ----

        static string CheckLasFile(byte[] data)
        {
            LasReadResult r = default(LasReadResult);
            LasReadResult rStream = default(LasReadResult);
            LasReadResult rFilt = default(LasReadResult);
            LasReadResult rFiltStream = default(LasReadResult);
            var filterOpts = new LasReadOptions { Classes = new byte[] { 2, 6 } };
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
#if NETCOREAPP
                    long before = GC.GetAllocatedBytesForCurrentThread();
#endif
                    r = LasReader.Read(data);
                    rStream = LasReader.Read(new LasReaderTests.ChunkedNonSeekableStream(data, 64));
                    rFilt = LasReader.Read(data, filterOpts);
                    rFiltStream = LasReader.Read(new LasReaderTests.ChunkedNonSeekableStream(data, 64), filterOpts);
#if NETCOREAPP
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
#endif
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            if (thrown != null) return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (allocated > 64L * 1024 * 1024 + 4000L * data.Length)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes ({r.Status})";
            string uErr = CheckLasPair(r, rStream, "unfiltered");
            if (uErr != "") return uErr;
            string fErr = CheckLasPair(rFilt, rFiltStream, "filtered");
            if (fErr != "") return fErr;
            return "";
        }

        static string CheckLasPair(LasReadResult r, LasReadResult rStream, string label)
        {
            if (r.Status != rStream.Status)
                return $"{label}: seekable status {r.Status} differs from non-seekable status {rStream.Status}";
            if ((r.UnexplainedBytes > 0) != (rStream.UnexplainedBytes > 0))
                return $"{label}: seekable UnexplainedBytes ({r.UnexplainedBytes}) disagrees with non-seekable ({rStream.UnexplainedBytes})";
            if (r.UnexplainedBytes > 0 && (string.IsNullOrEmpty(r.Message) || string.IsNullOrEmpty(rStream.Message)))
                return $"{label}: UnexplainedBytes > 0 without Message";
            if (r.Status == LasStatus.Ok) {
                if (!r.Ok || !rStream.Ok)
                    return label + ": Status is Ok but Ok property is false";
                LasPointCloud c = r.Cloud;
                LasPointCloud cs = rStream.Cloud;
                if (c == null || cs == null || c.Points == null || c.Classification == null || c.Intensity == null
                    || c.ReturnNumber == null || c.NumberOfReturns == null || c.ClassificationFlags == null)
                    return label + ": Ok with null cloud or attribute array";
                int n = c.Count;
                if (c.Classification.Length != n || c.Intensity.Length != n || c.ReturnNumber.Length != n
                    || c.NumberOfReturns.Length != n || c.ClassificationFlags.Length != n)
                    return label + ": Ok with mismatched attribute array lengths";
                if (c.Rgb != null && c.Rgb.Length != n)
                    return label + ": Ok with mismatched RGB array length";
                if (c.GpsTime != null && c.GpsTime.Length != n)
                    return label + ": Ok with mismatched GpsTime array length";
                if (c.Nir != null && c.Nir.Length != n)
                    return label + ": Ok with mismatched NIR array length";
                if (cs.Count != n || cs.CrsWkt != c.CrsWkt || cs.Bounds.Min != c.Bounds.Min || cs.Bounds.Max != c.Bounds.Max)
                    return label + ": seekable and non-seekable cloud metadata differ";
                if ((c.Rgb == null) != (cs.Rgb == null))
                    return label + ": seekable and non-seekable RGB presence differs";
                if ((c.GpsTime == null) != (cs.GpsTime == null))
                    return label + ": seekable and non-seekable GpsTime presence differs";
                if ((c.Nir == null) != (cs.Nir == null))
                    return label + ": seekable and non-seekable NIR presence differs";
                for (int i = 0; i < n; ++i) {
                    Vector3d p = c.Points[i];
                    if (double.IsNaN(p.x) || double.IsInfinity(p.x) || double.IsNaN(p.y) || double.IsInfinity(p.y)
                        || double.IsNaN(p.z) || double.IsInfinity(p.z))
                        return label + ": Ok with non-finite point coordinate";
                    if (p != cs.Points[i] || c.Classification[i] != cs.Classification[i]
                        || c.Intensity[i] != cs.Intensity[i] || c.ReturnNumber[i] != cs.ReturnNumber[i]
                        || c.NumberOfReturns[i] != cs.NumberOfReturns[i] || c.ClassificationFlags[i] != cs.ClassificationFlags[i]
                        || (c.Rgb != null && c.Rgb[i] != cs.Rgb[i])
                        || (c.GpsTime != null && BitConverter.DoubleToInt64Bits(c.GpsTime[i]) != BitConverter.DoubleToInt64Bits(cs.GpsTime[i]))
                        || (c.Nir != null && c.Nir[i] != cs.Nir[i]))
                        return label + ": seekable and non-seekable point " + i + " differ";
                }
            } else if (r.Ok || rStream.Ok || r.Cloud != null || r.Message == null || rStream.Cloud != null || rStream.Message == null) {
                return label + ": failure " + r.Status + " with Ok=true, a cloud, or without a message";
            }
            return "";
        }

        [Theory]
        [InlineData(0, 0)]
        [InlineData(1, 1)]
        [InlineData(2, 3)]
        [InlineData(3, 5)]
        [InlineData(4, 6)]
        [InlineData(4, 7)]
        [InlineData(5, 8)]
        public void MutatedLasFiles_ReadSafely(byte versionMinor, byte pointFormat)
        {
            byte[] valid = LasReaderTests.BuildSampleLasForFuzz(versionMinor, pointFormat);
            Assert.Equal("", CheckLasFile(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + versionMinor * 131 + pointFormat * 31 + 409);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckLasFile(data);
                if (failure != "") failures.Add($"las(1.{versionMinor},fmt={pointFormat}) seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }

#if LIGNITE_NET10
        // ---- in-house binary glTF 2.0 loader (LigniteDesktop.MachineModelLoader.ParseGlb) ----

        static string CheckMachineModelGlb(byte[] data)
        {
            LigniteDesktop.GlbScene scene = null;
            long allocated = 0;
            Exception thrown = null;
            bool finished = Timed.Finishes(() => {
                try {
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
                    scene = LigniteDesktop.MachineModelLoader.ParseGlb(data);
                    allocated = GC.GetAllocatedBytesForCurrentThread() - before;
                } catch (InvalidDataException) {
                    // Expected clean refusal on malformed/unsupported GLB input
                } catch (Exception e) {
                    thrown = e;
                }
            }, TimeBudget);
            if (!finished) return "no result within " + TimeBudget.TotalSeconds + " s";
            if (thrown != null) return "threw " + thrown.GetType().Name + ": " + thrown.Message;
            if (allocated > 64L * 1024 * 1024 + 4000L * data.Length)
                return $"allocated {allocated / (1024 * 1024)} MB for {data.Length} bytes";
            if (scene != null) {
                if (scene.TotalVertices < 0 || scene.TotalVertices > LigniteDesktop.MachineModelLoader.MaxVertices)
                    return $"invalid TotalVertices {scene.TotalVertices}";
                if (scene.TotalTriangles < 0 || scene.TotalTriangles * 3L > LigniteDesktop.MachineModelLoader.MaxIndices)
                    return $"invalid TotalTriangles {scene.TotalTriangles}";
                foreach (var node in scene.Nodes) {
                    if (node.Indices.Count % 3 != 0) return "node index count not divisible by 3";
                    foreach (var v in node.Vertices) {
                        if (!float.IsFinite(v.Pos.X) || !float.IsFinite(v.Pos.Y) || !float.IsFinite(v.Pos.Z)
                            || !float.IsFinite(v.Normal.X) || !float.IsFinite(v.Normal.Y) || !float.IsFinite(v.Normal.Z)
                            || !float.IsFinite(v.Color.X) || !float.IsFinite(v.Color.Y) || !float.IsFinite(v.Color.Z)
                            || !float.IsFinite(v.UV.X) || !float.IsFinite(v.UV.Y))
                            return "non-finite vertex attribute accepted";
                    }
                    foreach (uint idx in node.Indices) {
                        if (idx >= (uint)node.Vertices.Count) return $"index {idx} out of range for {node.Vertices.Count} vertices";
                    }
                }
            }
            return "";
        }

        [Fact]
        public void MutatedMachineModelGlbFiles_ReadSafely()
        {
            byte[] valid = MachineModelLoaderTests.BuildSampleGlbForFuzz();
            Assert.Equal("", CheckMachineModelGlb(valid));
            var failures = new List<string>();
            for (int seed = 0; seed < CasesPerFormat; ++seed) {
                var rand = new Random(seed * 7919 + 8081);
                byte[] data = Mutate(valid, false, rand, out string what);
                string failure = CheckMachineModelGlb(data);
                if (failure != "") failures.Add($"machine-glb seed {seed} ({what}): {failure}");
                if (failure.StartsWith("no result")) break;
            }
            Assert.True(failures.Count == 0, string.Join("\n", failures.Take(20)));
        }
#endif
    }
}
