using System;
using System.Collections.Generic;
using System.IO;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Writes and reads 3MF manufacturing extensions (<c>basematerials</c>, <c>m:colorgroup</c>,
    /// <c>t:trianglesets</c>, and <c>b:beamlattice</c>) using <see cref="ThreeMFWriter"/>,
    /// <see cref="ThreeMFReader"/>, and <see cref="BeamLattice3"/>.
    /// </summary>
    public static class ThreeMFExtensionsExample
    {
        /// <summary>
        /// Exports a grouped box with a <c>basematerials</c> group, an <c>m:colorgroup</c>,
        /// <c>t:trianglesets</c> generated from <see cref="DMesh3"/> triangle groups, and a
        /// <c>b:beamlattice</c> part into a deterministic in-memory 3MF package, then reads it back
        /// and tessellates the lattice to a closed watertight mesh.
        /// </summary>
        public static ThreeMFExtensionData RoundTripManufacturingPackage(
            out List<DMesh3> meshes,
            out DMesh3 tessellatedLattice)
        {
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(2.0, 2.0, 2.0))
            }.Generate().MakeDMesh();
            box.EnableTriangleGroups();
            int ti = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, ti++ < 6 ? 1 : 2);

            BeamLattice3 lattice = new BeamLattice3() {
                DefaultRadius = 0.25,
                DefaultCapMode = BeamLatticeCapMode.Sphere
            };
            lattice.Nodes.Add(new Vector3d(6.0, 0.0, 0.0));
            lattice.Nodes.Add(new Vector3d(10.0, 0.0, 0.0));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.3, 0.2, BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere));

            var writeExt = new ThreeMFWriteExtensions() {
                WriteTriangleSetsFromGroups = true,
                TriangleSetNameFunc = gid => gid == 1 ? "Shell" : "Core",
                TriangleSetIdentifierFunc = gid => "group_" + gid
            };
            writeExt.PropertyGroups[1] = ThreeMFPropertyGroup.CreateBaseMaterials(1, new[] {
                new ThreeMFBaseMaterial("PLA White", new Colorb(240, 240, 240, 255)),
                new ThreeMFBaseMaterial("TPU Blue", new Colorb(32, 128, 255, 255))
            });
            writeExt.PropertyGroups[2] = ThreeMFPropertyGroup.CreateColorGroup(2, new[] {
                new Colorb(255, 96, 0, 255)
            });
            writeExt.MeshExtensions = new List<ThreeMFMeshWriteExtensions>() {
                new ThreeMFMeshWriteExtensions() { ObjectPropertyGroupId = 1, ObjectPropertyIndex = 0 },
                new ThreeMFMeshWriteExtensions() { BeamLattice = lattice }
            };

            byte[] package;
            using (MemoryStream ms = new MemoryStream()) {
                var writer = new ThreeMFWriter();
                IOWriteResult wr = writer.Write(
                    ms,
                    new List<WriteMesh>() { new WriteMesh(box, "enclosure"), new WriteMesh(null, "strut") },
                    null,
                    WriteOptions.Defaults,
                    writeExt);
                if (wr.code != IOCode.Ok)
                    throw new IOException(wr.message);
                package = ms.ToArray();
            }

            var reader = new ThreeMFReader() { ConvertToMillimeters = false, ApplyTriangleSetsToGroups = true };
            var builder = new DMesh3Builder();
            using (MemoryStream ms = new MemoryStream(package)) {
                IOReadResult rr = reader.Read(ms, ReadOptions.Defaults, builder);
                if (rr.code != IOCode.Ok)
                    throw new IOException(rr.message);
            }

            meshes = builder.Meshes;
            tessellatedLattice = reader.Extensions.BeamLattices[0].ToDMesh3(radialSegments: 12);
            return reader.Extensions;
        }
    }
}
