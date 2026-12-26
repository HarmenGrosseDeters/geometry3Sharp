using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The claims of docs/guides/getting-started.md (contract audit, #1786 section 3); each test names its claim. The mapping is in
    /// docs/internal/qa/guide-claims.md.
    /// </summary>
    public class GuideGettingStartedClaimsTests
    {
        static string RepoFile(params string[] parts)
        {
            for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
                string f = Path.Combine(new[] { dir.FullName }.Concat(parts).ToArray());
                if (File.Exists(f)) return f;
            }
            throw new FileNotFoundException(string.Join("/", parts) + " above " + AppContext.BaseDirectory);
        }

        static DMesh3 Sphere(int n = 6) => new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh();

        // Guide claim: getting-started#project-file (targets net10.0 and netstandard2.0; no third-party runtime dependency: every package
        // reference is private; package validation against 1.0.324; XML docs and a .snupkg; IsAotCompatible on net10.0+; the legacy
        // geometry3Sharp.csproj has no gs mesh-processing classes such as MeshAutoRepair)
        [Fact]
        public void Guide_ProjectFile_TargetsDependenciesValidationAndSymbols()
        {
            XDocument p = XDocument.Load(RepoFile("geometry3Sharp_netstandard.csproj"));
            string Prop(string name) => p.Descendants(name).Select(e => e.Value).FirstOrDefault();
            Assert.Equal("net10.0;netstandard2.0", Prop("TargetFrameworks"));
            Assert.Equal("true", Prop("IsAotCompatible"));
            Assert.Equal("true", Prop("EnablePackageValidation"));
            Assert.Equal("1.0.324", Prop("PackageValidationBaselineVersion"));
            Assert.Equal("true", Prop("GenerateDocumentationFile"));
            Assert.Equal("true", Prop("IncludeSymbols"));
            Assert.Equal("snupkg", Prop("SymbolPackageFormat"));
            var refs = p.Descendants("PackageReference").ToList();
            Assert.All(refs, r => Assert.Equal("all", (string)r.Attribute("PrivateAssets")));
            Assert.Empty(p.Descendants("ProjectReference").Where(r => (string)r.Attribute("PrivateAssets") != "all" && (string)r.Attribute("ReferenceOutputAssembly") != "false"));
            string legacy = File.ReadAllText(RepoFile("geometry3Sharp.csproj"));
            Assert.DoesNotContain("MeshAutoRepair", legacy);
            Assert.Contains("<TargetFrameworkVersion>v4.6</TargetFrameworkVersion>", legacy);
        }

        // Guide claim: getting-started#namespaces (core types in g3; repair, alpha wrap, solidify, hole filling, wall thickness, deviation,
        // Hausdorff and geodesic distances, intrinsic triangulations, offset and terrain in gs)
        [Fact]
        public void Guide_Namespaces()
        {
            foreach (Type t in new[] { typeof(DMesh3), typeof(Vector3d), typeof(Remesher), typeof(Reducer), typeof(MeshPlaneCut), typeof(GridBox3Generator) })
                Assert.Equal("g3", t.Namespace);
            foreach (Type t in new[] { typeof(MeshAutoRepair), typeof(MeshRobustRepair), typeof(MeshAlphaWrap), typeof(MeshWindingNumberSolidify),
                typeof(SmoothedHoleFill), typeof(MeshWallThickness), typeof(MeshDeviation), typeof(MeshHausdorffDistance), typeof(MeshGeodesicDistance),
                typeof(IntrinsicTriangulation), typeof(MeshOffset), typeof(TerrainSlopeDesign) })
                Assert.Equal("gs", t.Namespace);
        }

        // Guide claim: getting-started#dmesh3-basics (a non-manifold AppendTriangle returns NonManifoldID, negative, and leaves the mesh as it
        // was; sparse ids; new DMesh3(other) keeps the ids, bCompact: true removes the gaps; positions double, attributes float)
        [Fact]
        public void Guide_DMesh3_Basics()
        {
            DMesh3 m = Sphere();
            Index3i t0 = m.GetTriangle(m.TriangleIndices().First());
            int extra = m.AppendVertex(new Vector3d(5, 5, 5));
            int before = m.TriangleCount;
            int r = m.AppendTriangle(t0.a, t0.b, extra);           // the edge (a, b) has two triangles already
            Assert.Equal(DMesh3.NonManifoldID, r);
            Assert.True(r < 0);
            Assert.Equal(before, m.TriangleCount);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            // sparse ids
            m.RemoveTriangle(m.TriangleIndices().First());
            m.RemoveVertex(extra);
            Assert.True(m.MaxTriangleID > m.TriangleCount);
            var copy = new DMesh3(m);
            Assert.Equal(m.TriangleIndices(), copy.TriangleIndices());
            Assert.Equal(m.MaxVertexID, copy.MaxVertexID);
            var compact = new DMesh3(m, bCompact: true);
            Assert.Equal(compact.TriangleCount, compact.MaxTriangleID);
            Assert.Equal(compact.VertexCount, compact.MaxVertexID);
            // double positions, float attributes
            Type[] one = { typeof(int) };
            Assert.Equal(typeof(Vector3d), typeof(DMesh3).GetMethod(nameof(DMesh3.GetVertex), one).ReturnType);
            Assert.Equal(typeof(Vector3f), typeof(DMesh3).GetMethod(nameof(DMesh3.GetVertexNormal), one).ReturnType);
            Assert.Equal(typeof(Vector3f), typeof(DMesh3).GetMethod(nameof(DMesh3.GetVertexColor), one).ReturnType);
            Assert.Equal(typeof(Vector2f), typeof(DMesh3).GetMethod(nameof(DMesh3.GetVertexUV), one).ReturnType);
        }

        // the whole input as it was: ids, positions, triangles, and the attributes and their values
        static void AssertSameMesh(DMesh3 expected, DMesh3 actual, string name)
        {
            Assert.True(Invariance.Difference(expected, actual) == "", name + ": " + Invariance.Difference(expected, actual));
            Assert.True(expected.HasVertexNormals == actual.HasVertexNormals && expected.HasVertexColors == actual.HasVertexColors
                && expected.HasVertexUVs == actual.HasVertexUVs && expected.HasTriangleGroups == actual.HasTriangleGroups, name + ": attributes");
            foreach (int v in expected.VertexIndices()) {
                if (expected.HasVertexNormals) Assert.True(expected.GetVertexNormal(v) == actual.GetVertexNormal(v), name + ": normal");
                if (expected.HasVertexUVs) Assert.True(expected.GetVertexUV(v) == actual.GetVertexUV(v), name + ": uv");
            }
            if (expected.HasTriangleGroups)
                foreach (int t in expected.TriangleIndices()) Assert.True(expected.GetTriangleGroup(t) == actual.GetTriangleGroup(t), name + ": group");
        }

        // a sphere with a zero-length edge: the repairs collapse it
        static DMesh3 WithZeroEdge(DMesh3 reference)
        {
            DMesh3 m = new DMesh3(reference);
            Index3i tz = m.GetTriangle(m.TriangleIndices().First());
            m.SetVertex(tz.a, m.GetVertex(tz.b));
            return m;
        }

        // Guide claim: getting-started#in-place-vs-new (in place: MeshAutoRepair, whose Mesh is then a compacted copy, MeshRobustRepair, whose
        // result is a new mesh in Mesh, Remesher, Reducer, MeshPlaneCut; a new mesh and the input unchanged: ExactMeshBoolean,
        // MeshWindingNumberSolidify, MeshAlphaWrap, QuadRemesher (a DPolyMesh), UVAtlasGenerator (AtlasMesh))
        [Fact]
        public void Guide_Mutability_InPlaceAndNewMesh()
        {
            DMesh3 reference = Sphere(8);
            reference.EnableTriangleGroups(1);
            // in place
            {
                DMesh3 m = new DMesh3(reference);
                var rem = new Remesher(m) { MinTriangleQuality = 0 }; rem.SetTargetEdgeLength(0.3); rem.BasicRemeshPass();
                Assert.NotEqual("", Invariance.Difference(reference, m));
                m = new DMesh3(reference);
                new Reducer(m).ReduceToTriangleCount(100);
                Assert.Equal(100, m.TriangleCount);
                m = new DMesh3(reference);
                Assert.True(new MeshPlaneCut(m, Vector3d.Zero, Vector3d.AxisZ).Cut());
                Assert.True(m.TriangleCount < reference.TriangleCount);
                // MeshAutoRepair: changes its input, then Mesh is a compacted copy
                DMesh3 defect = WithZeroEdge(reference);
                m = new DMesh3(defect);
                var auto = new MeshAutoRepair(m);
                Assert.True(auto.Apply());
                Assert.NotEqual("", Invariance.Difference(defect, m));
                Assert.NotSame(m, auto.Mesh);
                Assert.Equal(auto.Mesh.VertexCount, auto.Mesh.MaxVertexID);
                Assert.Equal(auto.Mesh.TriangleCount, auto.Mesh.MaxTriangleID);
                // MeshRobustRepair: its input is the working mesh, the result a new mesh in Mesh
                m = new DMesh3(defect);
                var robust = new MeshRobustRepair(m);
                Assert.True(robust.Apply());
                Assert.NotEqual("", Invariance.Difference(defect, m));
                Assert.NotSame(m, robust.Mesh);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(robust.Mesh));
            }
            // a new mesh, the input unchanged
            {
                DMesh3 a = new DMesh3(reference), b = new DMesh3(reference);
                MeshTransforms.Translate(b, new Vector3d(0.5, 0, 0));
                DMesh3 bRef = new DMesh3(b);
                var eb = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                Assert.True(eb.Compute());
                Assert.True(eb.Result.IsClosed());
                AssertSameMesh(reference, a, "ExactMeshBoolean A");
                AssertSameMesh(bRef, b, "ExactMeshBoolean B");
            }
            {
                DMesh3 a = new DMesh3(reference);
                var s = new MeshWindingNumberSolidify(a) { GridResolution = 24 };
                Assert.True(s.Compute());
                Assert.True(s.Result.IsClosed() && !ReferenceEquals(a, s.Result));
                AssertSameMesh(reference, a, "MeshWindingNumberSolidify");
            }
            {
                DMesh3 a = new DMesh3(reference);
                var w = new MeshAlphaWrap(a) { RelativeAlpha = 10 };
                Assert.True(w.Compute());
                Assert.True(w.Result.IsClosed() && !ReferenceEquals(a, w.Result));
                AssertSameMesh(reference, a, "MeshAlphaWrap");
            }
            {
                DMesh3 a = new DMesh3(reference);
                var q = new QuadRemesher(a) { TargetEdgeLength = 0.4 };
                Assert.Equal(QuadRemeshStatus.Success, q.Compute());
                Assert.True(q.Result.FaceCount > 0);
                AssertSameMesh(reference, a, "QuadRemesher");
            }
            {
                DMesh3 a = new DMesh3(reference);
                var u = new UVAtlasGenerator(a);
                Assert.True(u.Compute());
                Assert.True(u.AtlasMesh != null && !ReferenceEquals(a, u.AtlasMesh) && u.AtlasMesh.HasVertexUVs);
                AssertSameMesh(reference, a, "UVAtlasGenerator");
            }
        }

        // Guide claim: getting-started#building-meshes (the snippet compiles and runs: the direct tetrahedron is closed and outward, the
        // generators named exist; the snippet's lines are in the guide)
        [Fact]
        public void Guide_Snippet_BuildingMeshes()
        {
            string guide = File.ReadAllText(RepoFile("docs", "guides", "getting-started.md"));
            foreach (string line in new[] {
                "var tet = new DMesh3();",
                "int v0 = tet.AppendVertex(new Vector3d(0, 0, 0));",
                "int v1 = tet.AppendVertex(new Vector3d(1, 0, 0));",
                "int v2 = tet.AppendVertex(new Vector3d(0, 1, 0));",
                "int v3 = tet.AppendVertex(new Vector3d(0, 0, 1));",
                "tet.AppendTriangle(v0, v2, v1);   // outward counterclockwise winding",
                "tet.AppendTriangle(v0, v1, v3);",
                "tet.AppendTriangle(v1, v2, v3);",
                "tet.AppendTriangle(v2, v0, v3);",
                "DMesh3 box = new GridBox3Generator { EdgeVertices = 5 }.Generate().MakeDMesh();" })
                Assert.Contains(line, guide);

            var tet = new DMesh3();
            int v0 = tet.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = tet.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = tet.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = tet.AppendVertex(new Vector3d(0, 0, 1));
            tet.AppendTriangle(v0, v2, v1);   // outward counterclockwise winding
            tet.AppendTriangle(v0, v1, v3);
            tet.AppendTriangle(v1, v2, v3);
            tet.AppendTriangle(v2, v0, v3);
            DMesh3 box = new GridBox3Generator { EdgeVertices = 5 }.Generate().MakeDMesh();

            Assert.True(tet.IsClosed());
            Assert.Equal(1.0 / 6, MeshMeasurements.VolumeArea(tet, tet.TriangleIndices(), tet.GetVertex).x, 12);
            Assert.True(box.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x > 0);
            foreach (DMesh3 g in new[] {
                new TrivialBox3Generator().Generate().MakeDMesh(), new CappedCylinderGenerator().Generate().MakeDMesh(),
                new ConeGenerator().Generate().MakeDMesh(), Sphere() })
                Assert.True(g.TriangleCount > 0);
            Assert.True(new TubeGenerator { Vertices = new List<Vector3d> { Vector3d.Zero, Vector3d.AxisZ }, Polygon = Polygon2d.MakeCircle(0.1, 8) }.Generate().MakeDMesh().TriangleCount > 0);
        }

        static bool RoundTrips(double x, double o) => (x - o) + o == x;

        // Guide claim: getting-started#large-coordinates (one ulp is 2.2e-16 at 1.0, 1.1e-13 at 1000 and 9.3e-10 at a 5.6e6 northing)
        [Fact]
        public void Guide_LargeCoordinates_UlpTable()
        {
            double Ulp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x;   // (positive finite x; Math.BitIncrement does not exist on .NET Framework)
            Assert.InRange(Ulp(1.0), 2.2e-16, 2.3e-16);
            Assert.InRange(Ulp(1000.0), 1.1e-13, 1.2e-13);
            Assert.InRange(Ulp(5.6e6), 9.3e-10, 9.4e-10);
        }

        // Guide claim: getting-started#large-coordinates (a round offset, eg 500,000 / 5,600,000, round-trips bit for bit on UTM coordinates)
        [Fact]
        public void Guide_LargeCoordinates_RoundOffsetRoundTripsOnUtmCoordinates()
        {
            var rnd = new Random(1);
            for (int i = 0; i < 20000; ++i) {
                double e = 300000 + rnd.NextDouble() * 400000;       // UTM eastings near the central meridian
                double n = 4.0e6 + rnd.NextDouble() * 3.0e6;         // northing within a factor of two of 5.6e6
                Assert.True(RoundTrips(e, 500000.0), "easting " + e);
                Assert.True(RoundTrips(n, 5600000.0), "northing " + n);
            }
        }

        // Guide claim: getting-started#large-coordinates (the round-trip check detects an offset that is not exact)
        [Fact]
        public void Guide_LargeCoordinates_InexactOffsetIsDetected()
        {
            Assert.True(RoundTrips(5600123.456789012, 5600000.0));
            // the shifted value 292110.06... lies in a binade with a coarser grid than the coordinate 207889.94...: rounds
            Assert.False(RoundTrips(207889.94109718592, 500000.0));
        }

        // Guide claim: getting-started#large-coordinates (the snippet: MeshTransforms.Translate by the offset and back restores the mesh bit for bit when the offset is exact)
        [Fact]
        public void Guide_LargeCoordinates_TranslateAndBackRestoresMeshBitForBit()
        {
            DMesh3 mesh = Sphere();
            var offset = new Vector3d(500000, 5600000, 0);
            MeshTransforms.Translate(mesh, offset);          // UTM-like positions
            DMesh3 original = new DMesh3(mesh);
            bool exact = true;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                exact &= (p.x - offset.x) + offset.x == p.x && (p.y - offset.y) + offset.y == p.y;
            }
            Assert.True(exact);
            MeshTransforms.Translate(mesh, -offset);
            Assert.All(mesh.VertexIndices(), vid => Assert.True(Math.Abs(mesh.GetVertex(vid).x) < 2 && Math.Abs(mesh.GetVertex(vid).y) < 2));
            MeshTransforms.Translate(mesh, offset);
            foreach (int vid in mesh.VertexIndices()) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(original.GetVertex(vid).x), BitConverter.DoubleToInt64Bits(mesh.GetVertex(vid).x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(original.GetVertex(vid).y), BitConverter.DoubleToInt64Bits(mesh.GetVertex(vid).y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(original.GetVertex(vid).z), BitConverter.DoubleToInt64Bits(mesh.GetVertex(vid).z));
            }
        }

        // Guide claim: getting-started#large-coordinates (what the library does itself: TerrainSlopeDesign.LocalFrame, the slope kernel's internal XY origin, FitCircle2 centring, near-parallel 3D distances)
        [Fact]
        public void Guide_LargeCoordinates_LibraryHelpersExist()
        {
            Assert.NotNull(typeof(TerrainSlopeDesign).GetField("LocalFrame"));
            Assert.NotNull(typeof(TerrainSlopeDesign).GetField("UsedOrigin"));
            var pts = new Vector2d[8];
            for (int i = 0; i < pts.Length; ++i) {
                double a = i * Math.PI / 4;
                pts[i] = new Vector2d(500000 + 2 * Math.Cos(a), 5600000 + 2 * Math.Sin(a));
            }
            Assert.True(QuadraticFit2.FitCircle2(pts, out Circle2d c) < 1e-3);
            Assert.Equal(500000, c.Center.x, 6);
            Assert.Equal(5600000, c.Center.y, 6);
            Assert.Equal(2, c.Radius, 6);
        }
    }
}
