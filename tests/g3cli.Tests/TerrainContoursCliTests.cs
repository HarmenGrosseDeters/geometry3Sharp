// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.IO;
using System.Text.Json.Nodes;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class TerrainContoursCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public TerrainContoursCliTests(TestMeshes meshes) { m = meshes; }

        string WriteConeTin(string name)
        {
            string path = m.Path_(name);
            int n = 11;
            var grid = new HeightGrid(new double[n * n], n, n, 0.0, 0.0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double r = Math.Sqrt((i - 5.0) * (i - 5.0) + (j - 5.0) * (j - 5.0));
                    grid[i, j] = Math.Max(0.0, 10.0 - 2.0 * r);
                }
            StandardMeshWriter.WriteMesh(path, grid.BuildMesh(), WriteOptions.Defaults);
            return path;
        }

        [Fact]
        public void Contours_WritesGeoJsonAndInlineResult()
        {
            string tinPath = WriteConeTin("contours_cone.obj");
            string geoPath = m.Path_("contours_cone.geojson");

            var (exit, r) = Run("contours", tinPath, geoPath, "--interval", "2", "--base", "0", "--return-geojson");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(4, I(r["line_count"])); // levels 2, 4, 6, 8 (10 is peak -> no line)
            Assert.Equal(4, I(r["closed_count"]));
            Assert.Equal(0, I(r["open_count"]));
            Assert.True(File.Exists(geoPath));

            JsonNode fileDoc = JsonNode.Parse(File.ReadAllText(geoPath));
            Assert.Equal("FeatureCollection", S(fileDoc["type"]));
            var features = fileDoc["features"].AsArray();
            Assert.Equal(4, features.Count);
            foreach (JsonNode f in features) {
                Assert.Equal("Feature", S(f["type"]));
                Assert.Equal("LineString", S(f["geometry"]["type"]));
                Assert.True(B(f["properties"]["closed"]));
                var coords = f["geometry"]["coordinates"].AsArray();
                Assert.True(coords.Count >= 4); // closed LineString repeats first point
                Assert.Equal(D(coords[0][0]), D(coords[coords.Count - 1][0]), 12);
                Assert.Equal(D(coords[0][1]), D(coords[coords.Count - 1][1]), 12);
                Assert.Equal(D(f["properties"]["level"]), D(coords[0][2]), 12);
            }
            Assert.NotNull(r["result_geojson"]);
        }

        [Fact]
        public void Contours_ExplicitLevelsAndValidationErrors()
        {
            string tinPath = WriteConeTin("contours_val.obj");

            var (exitOk, rOk) = Run("contours", tinPath, "--levels", "6,8,10");
            Assert.Equal(0, exitOk);
            Assert.Equal(2, I(rOk["line_count"]));

            Assert.Equal(2, Run("contours", tinPath, "--interval", "0").exit);
            Assert.Equal(2, Run("contours", tinPath, "--interval", "-2").exit);
            Assert.Equal(2, Run("contours", tinPath, "--interval", "1", "--max-levels", "3").exit);
            Assert.Equal(2, Run("contours", tinPath, "--levels", "1,bad").exit);
        }

        [Fact]
        public void Profile_PointsGeoJsonAndGaps()
        {
            // Sloped terrain with interior hole
            string tinPath = m.Path_("profile_holed.obj");
            int n = 7;
            var grid = new HeightGrid(new double[n * n], n, n, 0.0, 0.0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    grid[i, j] = (i >= 2 && i <= 3 && j >= 2 && j <= 3) ? double.NaN : (double)i;
            StandardMeshWriter.WriteMesh(tinPath, grid.BuildMesh(), WriteOptions.Defaults);

            string outGeo = m.Path_("profile_out.geojson");
            var (exit, r) = Run("profile", tinPath, "--points", "-1,2.5;7,2.5", "--output", outGeo, "--return-geojson");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(8.0, D(r["total_length"]), 12);
            Assert.True(I(r["gap_count"]) >= 3); // outside left, interior hole, outside right
            Assert.True(I(r["sample_count"]) >= 4);
            Assert.True(File.Exists(outGeo));

            JsonNode geo = JsonNode.Parse(File.ReadAllText(outGeo));
            Assert.Equal("FeatureCollection", S(geo["type"]));
            Assert.Equal(2, geo["features"].AsArray().Count); // two terrain runs split by the hole

            // Inline GeoJSON path
            var (exit2, r2) = Run("profile", tinPath, "--path-geojson", "{\"type\":\"LineString\",\"coordinates\":[[0,0],[6,0]]}");
            Assert.Equal(0, exit2);
            Assert.Equal(0, I(r2["gap_count"]));
            Assert.Equal(7, I(r2["sample_count"]));

            // Validation errors: missing path, multiple path sources, malformed GeoJSON, duplicate key, empty semicolon item
            Assert.Equal(2, Run("profile", tinPath).exit);
            Assert.Equal(2, Run("profile", tinPath, "--points", "0,0;1,1", "--path-geojson", "{\"type\":\"LineString\",\"coordinates\":[[0,0],[1,1]]}").exit);
            Assert.Equal(2, Run("profile", tinPath, "--path-geojson", "{\"type\":\"LineString\",\"type\":\"LineString\",\"coordinates\":[[0,0],[1,1]]}").exit);
            Assert.Equal(2, Run("profile", tinPath, "--points", "0,0").exit);
            Assert.Equal(2, Run("profile", tinPath, "--points", "0,0;;1,1").exit);

            // Missing path file -> read_error (exit 3)
            var (exitMiss, rMiss) = Run("profile", tinPath, m.Path_("no_such_path.geojson"));
            Assert.Equal(3, exitMiss);
            Assert.Equal(ResultCodes.ReadError, S(rMiss["code"]));

            // File-based FeatureCollection path + single-point boundary graze -> Point GeoJSON feature
            string fcPath = m.Path_("graze_fc.geojson");
            File.WriteAllText(fcPath, "{\"type\":\"FeatureCollection\",\"features\":[{\"type\":\"Feature\",\"geometry\":{\"type\":\"LineString\",\"coordinates\":[[-1,1],[1,-1]]},\"properties\":{}}]}");
            var (exitGraze, rGraze) = Run("profile", tinPath, fcPath, "--return-geojson");
            Assert.Equal(0, exitGraze);
            Assert.Equal(1, I(rGraze["sample_count"]));
            Assert.Equal(2, I(rGraze["gap_count"]));
            Assert.Equal("Point", S(rGraze["result_geojson"]["features"][0]["geometry"]["type"]));

            // Duplicate explicit levels below max_levels must succeed (consistent with TerrainContours)
            var (exitDup, rDup) = Run("contours", tinPath, "--levels", "2,2,2", "--max-levels", "1");
            Assert.Equal(0, exitDup);
            Assert.Equal(1, I(rDup["level_count"]));

            // Non-height-field mesh -> operation_failed with contours_status / profile_status = not_height_field
            string overPath = m.Path_("overhang_cli.obj");
            File.WriteAllText(overPath, "v 0 0 0\nv 4 0 0\nv 0 4 0\nv 1 1 5\nv 5 1 5\nv 1 5 5\nf 1 2 3\nf 4 5 6\n");
            var (exitOvC, rOvC) = Run("contours", overPath, "--interval", "1");
            Assert.Equal(1, exitOvC);
            Assert.Equal("not_height_field", S(rOvC["contours_status"]));
            var (exitOvP, rOvP) = Run("profile", overPath, "--points", "0,0;3,3");
            Assert.Equal(1, exitOvP);
            Assert.Equal("not_height_field", S(rOvP["profile_status"]));
        }
    }
}
