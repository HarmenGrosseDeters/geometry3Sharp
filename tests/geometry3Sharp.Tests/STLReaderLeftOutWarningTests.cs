using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// STL stores no indices: a triangle with two corners at one point, or welded together by a tolerance, is not in the mesh
    /// that is read. The reader says how many.
    /// </summary>
    public class STLReaderLeftOutWarningTests
    {
        // a tetrahedron, and after it the given facets
        static (int triangles, List<string> warnings) Read(STLReader.Strategy strategy, params Vector3d[] extra)
        {
            Vector3d o = Vector3d.Zero, x = Vector3d.AxisX, y = Vector3d.AxisY, z = Vector3d.AxisZ;
            var corners = new List<Vector3d> { o, y, x, o, x, z, o, z, y, x, y, z };
            corners.AddRange(extra);
            var text = new StringBuilder("solid t\n");
            for (int i = 0; i < corners.Count; i += 3) {
                text.Append("facet normal 0 0 0\nouter loop\n");
                for (int j = 0; j < 3; ++j)
                    text.Append("vertex " + corners[i + j].x.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " "
                        + corners[i + j].y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " "
                        + corners[i + j].z.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "\n");
                text.Append("endloop\nendfacet\n");
            }
            text.Append("endsolid t\n");

            var warnings = new List<string>();
            var builder = new DMesh3Builder();
            var reader = new STLReader();
            reader.warningEvent += (w, data) => warnings.Add(w);
            var options = new ReadOptions();
            options.CustomFlags.Integers[STLReader.StrategyFlag] = (int)strategy;
            IOReadResult r = reader.Read(new StringReader(text.ToString()), options, builder);
            Assert.Equal(IOCode.Ok, r.code);
            return (builder.Meshes[0].TriangleCount, warnings);
        }

        [Theory]
        [InlineData(STLReader.Strategy.AutoBestResult)]
        [InlineData(STLReader.Strategy.IdenticalVertexWeld)]
        [InlineData(STLReader.Strategy.TolerantVertexWeld)]
        public void CornersAtOnePoint_AreCounted(STLReader.Strategy strategy)
        {
            var (triangles, warnings) = Read(strategy, Vector3d.Zero, Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.AxisZ);
            Assert.Equal(4, triangles);
            Assert.Equal("STL: 2 triangles left out, two of their corners are one vertex after welding", Assert.Single(warnings));
        }

        [Theory]
        [InlineData(STLReader.Strategy.AutoBestResult)]
        [InlineData(STLReader.Strategy.IdenticalVertexWeld)]
        [InlineData(STLReader.Strategy.TolerantVertexWeld)]
        public void WholeFile_NoWarning(STLReader.Strategy strategy)
        {
            var (triangles, warnings) = Read(strategy);
            Assert.Equal(4, triangles);
            Assert.Empty(warnings);
        }

        [Fact]
        public void TolerantWeld_CountsWhatItsToleranceCollapsed()
        {
            // the corners 1e-9 apart are one vertex for the default tolerance 1e-6, two for the identical weld
            Vector3d p = new Vector3d(5, 0, 0), q = new Vector3d(5, 1e-9, 0), r = new Vector3d(6, 0, 0);
            var (triangles, warnings) = Read(STLReader.Strategy.TolerantVertexWeld, p, q, r);
            Assert.Equal(4, triangles);
            Assert.Equal("STL: 1 triangles left out, two of their corners are one vertex after welding", Assert.Single(warnings));
            var identical = Read(STLReader.Strategy.IdenticalVertexWeld, p, q, r);
            Assert.Equal(5, identical.triangles);
            Assert.Empty(identical.warnings);
        }
    }
}
