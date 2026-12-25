using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.CylinderA
{
    [Trait("BugHunt", "Confirmed")]
    public class CylinderATests
    {
        static Vector3d FaceNormal(MeshGenerator g, Index3i t, out double area)
        {
            Vector3d a = g.vertices[t.a], b = g.vertices[t.b], c = g.vertices[t.c];
            Vector3d n = (b - a).Cross(c - a);
            area = 0.5 * n.Length;
            return n.Normalized;
        }

        /// <summary> smallest dot product of a triangle's geometric normal with the stored normals of its corners </summary>
        static double WorstAgreement(MeshGenerator g)
        {
            double worst = 2;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                double area;
                Vector3d n = FaceNormal(g, t, out area);
                if (area < 1e-9)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    Vector3d vn = (Vector3d)g.normals[t[j]];
                    worst = Math.Min(worst, n.Dot(vn));
                }
            }
            return worst;
        }

        /// <summary> all corners of the non-degenerate triangles facing along 'outward' must have exactly that unit normal </summary>
        static void CheckFlatFace(string name, MeshGenerator g, Vector3d outward, List<string> problems)
        {
            int found = 0;
            string bad = null;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                double area;
                Vector3d n = FaceNormal(g, t, out area);
                if (area < 1e-9 || n.Dot(outward) < 0.9999)
                    continue;
                found++;
                for (int j = 0; j < 3; ++j) {
                    Vector3d vn = (Vector3d)g.normals[t[j]];
                    if (vn.Distance(outward) > 1e-4)
                        bad = "normal " + vn + ", expected " + outward;
                }
            }
            if (found == 0)
                problems.Add(name + ": no such face");
            if (bad != null)
                problems.Add(name + ": " + bad);
        }

        // Wedge 0..90 degrees: the start face looks along -z, the end face along -x; both normals have length 1
        [Fact]
        public void WedgeFaces_NormalsHaveUnitLength()
        {
            var problems = new List<string>();
            var cyl = new CappedCylinderGenerator() { Height = 1, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
            cyl.Generate();
            CheckFlatFace("cylinder start face", cyl, new Vector3d(0, 0, -1), problems);
            CheckFlatFace("cylinder end face", cyl, new Vector3d(-1, 0, 0), problems);
            var cone = new ConeGenerator() { BaseRadius = 1, Height = 2, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
            cone.Generate();
            CheckFlatFace("cone start face", cone, new Vector3d(0, 0, -1), problems);
            CheckFlatFace("cone end face", cone, new Vector3d(-1, 0, 0), problems);
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // A cone wedge made with TopRadius = 0 (or BaseRadius = 0): only the direction is checked, not the length
        [Fact]
        public void WedgeFaces_ZeroRadius_NormalIsNotZero()
        {
            var problems = new List<string>();
            for (int k = 0; k < 2; ++k) {
                var g = new CappedCylinderGenerator() { BaseRadius = k, TopRadius = 1 - k, Height = 1, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
                g.Generate();
                for (int i = 0; i < g.triangles.Count; ++i) {
                    Index3i t = g.triangles[i];
                    double area;
                    FaceNormal(g, t, out area);
                    if (area < 1e-9)
                        continue;       // the collapsed half of a face
                    for (int j = 0; j < 3; ++j) {
                        if (((Vector3d)g.normals[t[j]]).Length < 1e-3)
                            problems.Add("BaseRadius " + k + ": triangle " + i + " (group " + g.groups[i] + ", area " + area + ") has a zero normal");
                    }
                }
            }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // "-1 if not Capped", also when the instance was used with Capped = true before
        [Fact]
        public void GeneralizedCylinder_CapCentersAreResetWithoutCaps()
        {
            var g = new VerticalGeneralizedCylinderGenerator() {
                Sections = new MeshGenerator.CircularSection[] { new MeshGenerator.CircularSection(1, 0), new MeshGenerator.CircularSection(1, 2) },
                Slices = 8, NoSharedVertices = false };
            g.Generate();
            Assert.Equal(16, g.startCapCenterIndex);
            Assert.Equal(17, g.endCapCenterIndex);
            g.Capped = false;
            g.Generate();
            Assert.Equal(16, g.vertices.Count);
            Assert.Equal(-1, g.startCapCenterIndex);
            Assert.Equal(-1, g.endCapCenterIndex);
        }

        // Angles given from 90 down to 0: the same quarter as 0..90. Volume = 4 * sin(22.5 deg) / 2 * height
        [Fact]
        public void CappedCylinder_DescendingAngles_PositiveVolume()
        {
            var g = new CappedCylinderGenerator() { StartAngleDeg = 90, EndAngleDeg = 0, Slices = 5, Height = 1 };
            try {
                g.Generate();
            } catch (ArgumentException) { return; }      // refusing the range is fine as well
            double vol = 0;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                Vector3d a = g.vertices[t.a], b = g.vertices[t.b], c = g.vertices[t.c];
                vol += a.Dot(b.Cross(c)) / 6;
            }
            double expected = 2 * Math.Sin(Math.PI / 8);
            double rest = 2 * Math.Sin(3 * Math.PI / 8);     // the other reading, from 90 through 360: 270 degrees in four slices
            Assert.True(Math.Abs(vol - expected) < 1e-4 || Math.Abs(vol - rest) < 1e-4, "signed volume " + vol + ", expected " + expected + " or " + rest);
        }
    }
}
