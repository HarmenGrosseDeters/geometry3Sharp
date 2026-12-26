using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using System.Linq;
using System.Text;

namespace g3
{
	/// <summary>
	/// gradientspace OBJ writer
	/// 
	/// Writes all meshes into one OBJ file (no "o" lines, indices continue across meshes). Vertex colors are
	/// written as "v x y z r g b". Normals, colors and UVs are written if enabled in the options and present in the mesh;
	/// a separate UV layer in WriteMesh.UVs replaces per-vertex UVs. With options.bWriteGroups, triangles are
	/// written sorted by group under "g" lines. With options.bWriteMaterials, OBJMaterial entries of WriteMesh.Materials
	/// are written to options.MaterialFilePath (via OpenStreamF) and referenced with mtllib/usemtl.
	/// A "g" or "usemtl" line holds for all faces after it, also those of the next mesh. So the faces of a mesh without groups that
	/// follow a group are written under "g default", and triangles without a material that follow one with a material get
	/// "usemtl default", a grey material added to the .mtl file. Different materials with one name are written
	/// under different names ("name", "name_2").
	/// Coordinates use default double formatting (options.RealPrecisionDigits is ignored).
	/// Only the TextWriter overload is implemented.
	/// 
	/// [TODO] options to preserve vertex and triangle indices
	/// 
	/// </summary>
    public class OBJWriter : IMeshWriter
    {
        /// <summary>
        /// Stream-opener used for the .mtl file. Override to write to something other than a file.
        /// </summary>
        public Func<string, Stream> OpenStreamF = (sFilename) => {
            return File.Open(sFilename, FileMode.Create);
        };
        /// <summary> Called on the stream returned by OpenStreamF when the .mtl file is written </summary>
        public Action<Stream> CloseStreamF = (stream) => {
            stream.Dispose();
        };

        /// <summary> Prefix for group names, followed by the group ID. Default "mmGroup", compatible w/ meshmixer. Overridden by options.groupNamePrefix if set. </summary>
        public string GroupNamePrefix = "mmGroup";
        /// <summary> Use this to replace standard group names w/ your own. Overridden by options.GroupNameF if set. </summary>
        public Func<int, string> GroupNameF = null;

        /// <summary> Not supported, OBJ is a text format. Throws NotImplementedException. </summary>
        public IOWriteResult Write(BinaryWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            // [RMS] not supported
            throw new NotImplementedException();
        }

        /// <summary>
        /// Write meshes as OBJ text. If OpenStreamF returns null for the .mtl file, the meshes are written without materials and the
        /// result is FileAccessError.
        /// </summary>
        public IOWriteResult Write(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, true, false, out nonFinite) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            foreach (WriteMesh wm in vMeshes) {
                if (wm.UVs != null && wm.UVs.TriangleUVs.Length < wm.Mesh.MaxTriangleID && wm.UVs.TriangleUVs.Length != wm.Mesh.TriangleCount)
                    return new IOWriteResult(IOCode.WriterError, string.Format("the separate UV layer has {0} triangles, its mesh has {1}",
                        wm.UVs.TriangleUVs.Length, wm.Mesh.TriangleCount));
            }
            // (the options hold for this call only, so the fields are not changed)
            WriteState state = new WriteState() {
                GroupNamePrefix = options.groupNamePrefix ?? GroupNamePrefix,
                GroupNameF = options.GroupNameF ?? GroupNameF
            };

            int nAccumCountV = 1;       // OBJ indices always start at 1
            int nAccumCountN = 1;
            int nAccumCountUV = 1;

			// collect materials
			string sMaterialLib = "";
			int nHaveMaterials = 0;
			IOWriteResult result = new IOWriteResult(IOCode.Ok, "");
			if ( options.bWriteMaterials && options.MaterialFilePath.Length > 0 ) {
				List<GenericMaterial> vMaterials = MeshIOUtil.FindUniqueMaterialList(vMeshes);
				// a material that is not an OBJMaterial has no .mtl definition: its faces get the default material
				List<GenericMaterial> others = vMaterials.FindAll((m) => m != null && m is OBJMaterial == false);
				vMaterials.RemoveAll(others.Contains);
				// (one with the name of an OBJMaterial in the list keeps that one's definition, as before)
				List<GenericMaterial> namesakes = others.FindAll((m) => vMaterials.Exists((o) => o != null && o.name == m.name));
				others.RemoveAll(namesakes.Contains);
				int nUsed = others.FindAll((m) => is_used(vMeshes, m)).Count;
				if (nUsed > 0 || needs_default_material(vMeshes))
					vMaterials.Add(state.DefaultMaterial);
				IOWriteResult ok = write_materials(vMaterials, options, state.MaterialNames);
				if ( ok.code == IOCode.Ok ) {
					foreach (GenericMaterial namesake in namesakes)
						state.MaterialNames[namesake] = namesake.name ?? "";
					foreach (GenericMaterial other in others)
						state.MaterialNames[other] = nUsed > 0 ? state.MaterialNames[state.DefaultMaterial] : "";
					if (nUsed > 0)
						result = new IOWriteResult(IOCode.Ok, nUsed + " materials are not OBJMaterial: their faces are written with the default material");
					sMaterialLib = Path.GetFileName(options.MaterialFilePath);
					nHaveMaterials = vMeshes.Count;
				} else {
					result = new IOWriteResult(ok.code, "The meshes are written without their materials: " + ok.message);
				}
			}


            if ( options.AsciiHeaderFunc != null)
                writer.WriteLine( options.AsciiHeaderFunc());

			if ( sMaterialLib != "" )
				writer.WriteLine("mtllib {0}", sMaterialLib);

            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;

                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, vMeshes.Count);

                bool bVtxColors = options.bPerVertexColors && mesh.HasVertexColors;
                bool bNormals = options.bPerVertexNormals && mesh.HasVertexNormals;

				// use separate UV set if we have it, otherwise write per-vertex UVs if we have those
				bool bVtxUVs = options.bPerVertexUVs && mesh.HasVertexUVs;
				if ( vMeshes[mi].UVs != null )
					bVtxUVs = false;

				int[] mapV = new int[mesh.MaxVertexID];
				// vn and vt records are counted separately from v records, as not every mesh may have them
				int[] mapN = (bNormals) ? new int[mesh.MaxVertexID] : null;
				int[] mapVtxUV = (bVtxUVs) ? new int[mesh.MaxVertexID] : null;

				// write vertices for this mesh
                foreach ( int vi in mesh.VertexIndices() ) { 
					mapV[vi] = nAccumCountV++;
                    Vector3d v = mesh.GetVertex(vi);
                    if ( bVtxColors ) {
                        Vector3d c = mesh.GetVertexColor(vi);
                        writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "v {0} {1} {2} {3} {4} {5}", MeshIOUtil.FormatDouble(v[0]), MeshIOUtil.FormatDouble(v[1]), MeshIOUtil.FormatDouble(v[2]),
                            MeshIOUtil.FormatFixed(c[0], 8), MeshIOUtil.FormatFixed(c[1], 8), MeshIOUtil.FormatFixed(c[2], 8)));
                    } else {
                        writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "v {0} {1} {2}", MeshIOUtil.FormatDouble(v[0]), MeshIOUtil.FormatDouble(v[1]), MeshIOUtil.FormatDouble(v[2])));
                    }

					if ( bNormals ) {
						mapN[vi] = nAccumCountN++;
                        Vector3d n = mesh.GetVertexNormal(vi);
                        writer.WriteLine("vn " + MeshIOUtil.FormatFixed(n[0], 10) + " " + MeshIOUtil.FormatFixed(n[1], 10) + " " + MeshIOUtil.FormatFixed(n[2], 10));
                    }

					if ( bVtxUVs ) {
						mapVtxUV[vi] = nAccumCountUV++;
						Vector2f uv = mesh.GetVertexUV(vi);
						writer.WriteLine("vt " + MeshIOUtil.FormatFixed(uv.x, 10) + " " + MeshIOUtil.FormatFixed(uv.y, 10));
					}
                }

                // write independent UVs for this mesh, if we have them
				IIndexMap mapUV = (bVtxUVs) ? new IndexMap(mapVtxUV, mapVtxUV.Length) : null;
                DenseUVMesh uvSet = null;
                if ( vMeshes[mi].UVs != null ) {
                    uvSet = vMeshes[mi].UVs;
                    int nUV = uvSet.UVs.Length;
					IndexMap fullMap = new IndexMap(false, nUV);   // [TODO] do we really need a map here? is just integer shift, no?
                    for (int ui = 0; ui < nUV; ++ui) {
                        writer.WriteLine("vt " + MeshIOUtil.FormatFixed(uvSet.UVs[ui].x, 8) + " " + MeshIOUtil.FormatFixed(uvSet.UVs[ui].y, 8));
						fullMap[ui] = nAccumCountUV++;
                    }
					mapUV = fullMap;
                }

				// check if we need to write usemtl lines for this mesh
				bool bWriteMaterials = nHaveMaterials > 0 
                        && vMeshes[mi].TriToMaterialMap != null 
                        && vMeshes[mi].Materials != null ;

                // various ways we can write triangles to minimize state changes...
                if (options.bWriteGroups && mesh.HasTriangleGroups)
                    write_triangles_bygroup(writer, vMeshes[mi], mapV, uvSet, mapUV, mapN, bWriteMaterials, state);
                else
					write_triangles_flat(writer, vMeshes[mi], mapV, uvSet, mapUV, mapN, bWriteMaterials, state);

                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi+1, vMeshes.Count);
            }


            return result;
        }



		// what one call of Write() has written so far
		class WriteState
		{
			public string GroupNamePrefix;
			public Func<int, string> GroupNameF;
			public bool GroupActive;            // the faces written next would belong to a group of a mesh
			public bool MaterialActive;         // the faces written next would have the material of a triangle before them
			// the name of each material in the .mtl file
			public Dictionary<GenericMaterial, string> MaterialNames = new Dictionary<GenericMaterial, string>();
			public OBJMaterial DefaultMaterial = new OBJMaterial() { name = "default", Kd = new Vector3f(0.8f, 0.8f, 0.8f) };
		}


		// index of the triangle's material in write_mesh.Materials, or -1 if it has none
		static int material_index(ref WriteMesh write_mesh, int ti)
		{
			if (write_mesh.TriToMaterialMap == null || write_mesh.Materials == null)
				return -1;
			int mi = write_mesh.TriToMaterialMap[ti];
			return (mi >= 0 && mi < write_mesh.Materials.Count && write_mesh.Materials[mi] != null) ? mi : -1;
		}

		static bool is_used(List<WriteMesh> vMeshes, GenericMaterial material)
		{
			for (int k = 0; k < vMeshes.Count; ++k) {
				WriteMesh wm = vMeshes[k];
				foreach (int ti in wm.Mesh.TriangleIndices()) {
					int mi = material_index(ref wm, ti);
					if (mi >= 0 && wm.Materials[mi] == material)
						return true;
				}
			}
			return false;
		}

		// is there a triangle without a material in or after a mesh that has one with a material
		static bool needs_default_material(List<WriteMesh> vMeshes)
		{
			bool bWith = false;
			for (int k = 0; k < vMeshes.Count; ++k) {
				WriteMesh wm = vMeshes[k];
				bool bWithout = false;
				foreach (int ti in wm.Mesh.TriangleIndices()) {
					if (material_index(ref wm, ti) >= 0)
						bWith = true;
					else
						bWithout = true;
					if (bWith && bWithout)
						return true;
				}
			}
			return false;
		}


		// Entry of the separate UV layer: by triangle id, or (a mesh with deleted triangles, and an entry for each that is left) by
		// the position of the triangle. null if it is by id
		static int[] uv_entries(IMesh mesh, DenseUVMesh uvSet)
		{
			if (uvSet == null || uvSet.TriangleUVs.Length >= mesh.MaxTriangleID)
				return null;
			int[] entries = new int[mesh.MaxTriangleID];
			int n = 0;
			foreach (int ti in mesh.TriangleIndices())
				entries[ti] = n++;
			return entries;
		}


		// write triangles of mesh with re-ordering to minimize group changes
		// (note: this may mean lots of material changes, depending on mesh...)
		void write_triangles_bygroup(TextWriter writer, WriteMesh write_mesh, int[] mapV, DenseUVMesh uvSet, IIndexMap mapUV, int[] mapN, bool bMaterials, WriteState state)
        {
            // This makes N passes over mesh indices, but doesn't use much extra memory.
            // would there be a faster way? could construct integer-pointer-list during initial
            // scan, this would need O(N) memory but then write is effectively O(N) instead of O(N*k)

            IMesh mesh = write_mesh.Mesh;
            bool bUVs = (mapUV != null);
            bool bNormals = (mapN != null);

            int[] uvEntries = uv_entries(mesh, uvSet);

            HashSet<int> vGroups = new HashSet<int>();
            foreach (int ti in mesh.TriangleIndices())
                vGroups.Add(mesh.GetTriangleGroup(ti));

            List<int> sortedGroups = new List<int>(vGroups);
            sortedGroups.Sort();
            foreach ( int g in sortedGroups ) {
                string group_name;
                if (state.GroupNameF != null) {
                    group_name = state.GroupNameF(g);
                } else {
                    group_name = string.Format("{0}{1}", state.GroupNamePrefix, g);
                }
                writer.WriteLine("g " + group_name);
                state.GroupActive = true;

                // Reset active material per group so each group explicitly declares its material.
                int cur_material = -1;

                foreach (int ti in mesh.TriangleIndices() ) {
                    if (mesh.GetTriangleGroup(ti) != g)
                        continue;

                    update_material(writer, ti, ref write_mesh, bMaterials, ref cur_material, state);

                    Index3i tri = mesh.GetTriangle(ti);
                    Index3i t = new Index3i(mapV[tri.a], mapV[tri.b], mapV[tri.c]);
                    Index3i tn = bNormals ? new Index3i(mapN[tri.a], mapN[tri.b], mapN[tri.c]) : t;

                    if (bUVs) {
						Index3i tuv = (uvSet != null) ? uvSet.TriangleUVs[uvEntries == null ? ti : uvEntries[ti]] : tri;
                        tuv[0] = mapUV[tuv[0]];
                        tuv[1] = mapUV[tuv[1]];
                        tuv[2] = mapUV[tuv[2]];
                        write_tri(writer, ref t, bNormals, ref tn, true, ref tuv);
                    } else {
                        write_tri(writer, ref t, bNormals, ref tn, false, ref t);
                    }

                }
            }
        }


		// sequential write of input mesh triangles. preserves triangle IDs up to constant shift.
		void write_triangles_flat(TextWriter writer, WriteMesh write_mesh, int[] mapV, DenseUVMesh uvSet, IIndexMap mapUV, int[] mapN, bool bMaterials, WriteState state)
        {
            bool bUVs = (mapUV != null);
            bool bNormals = (mapN != null);

			int cur_material = -1;

			IMesh mesh = write_mesh.Mesh;
			int[] uvEntries = uv_entries(mesh, uvSet);
            foreach (int ti in mesh.TriangleIndices() ) { 
				if (state.GroupActive) {
					writer.WriteLine("g default");
					state.GroupActive = false;
				}
				update_material(writer, ti, ref write_mesh, bMaterials, ref cur_material, state);

                Index3i tri = mesh.GetTriangle(ti);
                Index3i t = new Index3i(mapV[tri.a], mapV[tri.b], mapV[tri.c]);
                Index3i tn = bNormals ? new Index3i(mapN[tri.a], mapN[tri.b], mapN[tri.c]) : t;

                if (bUVs) {
					Index3i tuv = (uvSet != null) ? uvSet.TriangleUVs[uvEntries == null ? ti : uvEntries[ti]] : tri;
                    tuv[0] = mapUV[tuv[0]];
                    tuv[1] = mapUV[tuv[1]];
                    tuv[2] = mapUV[tuv[2]];
                    write_tri(writer, ref t, bNormals, ref tn, true, ref tuv);
                } else {
                    write_tri(writer, ref t, bNormals, ref tn, false, ref t);
                }
            }
        }

		// write a usemtl line if the triangle has another material than the face before it
		static void update_material(TextWriter writer, int ti, ref WriteMesh write_mesh, bool bMaterials, ref int cur_material, WriteState state)
		{
			int mi = bMaterials ? material_index(ref write_mesh, ti) : -1;
			if (mi >= 0) {
				if (mi != cur_material)
					writer.WriteLine("usemtl " + state.MaterialNames[write_mesh.Materials[mi]]);
				cur_material = mi;
				state.MaterialActive = true;
			} else if (state.MaterialActive) {
				writer.WriteLine("usemtl " + state.MaterialNames[state.DefaultMaterial]);
				cur_material = -1;
				state.MaterialActive = false;
			}
		}

		/// <summary>
		/// Write a usemtl line if the triangle has a material other than cur_material. Write() no longer calls it: it knows neither
		/// triangles without a material after one with a material, nor two materials with one name.
		/// </summary>
		public void set_current_material(TextWriter writer, int ti, WriteMesh mesh, ref int cur_material) 
		{
			int mi = mesh.TriToMaterialMap[ti];
			if ( mi != cur_material && mi >= 0 && mi < mesh.Materials.Count ) {
				writer.WriteLine("usemtl " + mesh.Materials[mi].name );
				cur_material = mi;
			}
		}


		// actually write triangle line, in proper OBJ format
        void write_tri(TextWriter writer, ref Index3i t, bool bNormals, ref Index3i tn, bool bUVs, ref Index3i tuv)
        {
            if ( bNormals == false && bUVs == false ) {
                writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "f {0} {1} {2}", t[0], t[1], t[2]));
            } else if ( bNormals == true && bUVs == false ) {
                writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "f {0}//{3} {1}//{4} {2}//{5}", t[0], t[1], t[2], tn[0], tn[1], tn[2]));
            } else if ( bNormals == false && bUVs == true ) {
                writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "f {0}/{3} {1}/{4} {2}/{5}", t[0], t[1], t[2], tuv[0], tuv[1], tuv[2]));
            } else {
                writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "f {0}/{3}/{6} {1}/{4}/{7} {2}/{5}/{8}", t[0], t[1], t[2], tuv[0], tuv[1], tuv[2], tn[0], tn[1], tn[2]));
            }
        }



		// write .mtl file. names gets the name of each material there: a name stands for one definition, so a second material with the
		// same name and another definition gets a name of its own, and one with the same definition is not written again
		IOWriteResult write_materials(List<GenericMaterial> vMaterials, WriteOptions options, Dictionary<GenericMaterial, string> names)
		{
            Stream stream = OpenStreamF(options.MaterialFilePath);
            if (stream == null)
                return new IOWriteResult(IOCode.FileAccessError, "Could not open file " + options.MaterialFilePath + " for writing");


            try { 
                StreamWriter w = new StreamWriter(stream);

                Dictionary<string, string> written = new Dictionary<string, string>();      // name in the file -> definition
                HashSet<string> given = new HashSet<string>();
                foreach (GenericMaterial gmat in vMaterials) {
                    if (gmat != null)
                        given.Add(gmat.name ?? "");
                }

			    foreach ( GenericMaterial gmat in vMaterials ) {
				    if ( gmat == null )
					    continue;
				    string name = gmat.name ?? "";
				    names[gmat] = name;
				    if ( gmat is OBJMaterial == false )
					    continue;

				    string definition = material_definition(gmat as OBJMaterial);
				    string unique = name;
				    if ( written.ContainsKey(name) && written[name] != definition ) {
					    int k = 2;
					    do {
						    unique = name + "_" + (k++).ToString(CultureInfo.InvariantCulture);
					    } while ( given.Contains(unique) || (written.ContainsKey(unique) && written[unique] != definition) );
				    }
				    names[gmat] = unique;
				    if ( written.ContainsKey(unique) )
					    continue;
				    written[unique] = definition;
				    w.WriteLine("newmtl {0}", unique);
				    w.Write(definition);
			    }
                w.Flush();

            } finally {
                CloseStreamF(stream);
            }

			return IOWriteResult.Ok;
		}


		// the lines of a material in the .mtl file, after its newmtl line
		static string material_definition(OBJMaterial mat)
		{
			StringWriter w = new StringWriter(CultureInfo.InvariantCulture);
			if ( mat.Ka != GenericMaterial.Invalid )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Ka {0} {1} {2}", mat.Ka.x, mat.Ka.y, mat.Ka.z));
			if ( mat.Kd != GenericMaterial.Invalid)
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Kd {0} {1} {2}", mat.Kd.x, mat.Kd.y, mat.Kd.z));
			if ( mat.Ks != GenericMaterial.Invalid )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Ks {0} {1} {2}", mat.Ks.x, mat.Ks.y, mat.Ks.z));
			if ( mat.Ke != GenericMaterial.Invalid )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Ke {0} {1} {2}", mat.Ke.x, mat.Ke.y, mat.Ke.z));
			if ( mat.Tf != GenericMaterial.Invalid )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Tf {0} {1} {2}", mat.Tf.x, mat.Tf.y, mat.Tf.z));
			if ( mat.d != Single.MinValue )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "d {0}", mat.d));
			if ( mat.Ns != Single.MinValue )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Ns {0}", mat.Ns));
			if ( mat.Ni != Single.MinValue )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "Ni {0}", mat.Ni));
			if ( mat.sharpness != Single.MinValue )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "sharpness {0}", mat.sharpness));
			if ( mat.illum != -1 )
				w.WriteLine(string.Format(CultureInfo.InvariantCulture, "illum {0}", mat.illum));

			if ( mat.map_Ka != null && mat.map_Ka != "" )
				w.WriteLine("map_Ka {0}", mat.map_Ka);
			if ( mat.map_Kd != null && mat.map_Kd != "" )
				w.WriteLine("map_Kd {0}", mat.map_Kd);
			if ( mat.map_Ks != null && mat.map_Ks != "" )
				w.WriteLine("map_Ks {0}", mat.map_Ks);
			if ( mat.map_Ke != null && mat.map_Ke != "" )
				w.WriteLine("map_Ke {0}", mat.map_Ke);
			if ( mat.map_d != null && mat.map_d != "" )
				w.WriteLine("map_d {0}", mat.map_d);
			if ( mat.map_Ns != null && mat.map_Ns != "" )
				w.WriteLine("map_Ns {0}", mat.map_Ns);

			if ( mat.bump != null && mat.bump != "" )
				w.WriteLine("bump {0}", mat.bump);
			if ( mat.disp != null && mat.disp != "" )
				w.WriteLine("disp {0}", mat.disp);
			if ( mat.decal != null && mat.decal != "" )
				w.WriteLine("decal {0}", mat.decal);
			if ( mat.refl != null && mat.refl != "" )
				w.WriteLine("refl {0}", mat.refl);
			return w.ToString();
		}


    }
}
