using g3;

/// <summary> reads a mesh file for the benchmark programs (shared by Program and Profile; Profile is also compiled into the test project, #2529) </summary>
static class BenchMesh
{
    public static DMesh3 Load(string meshFile)
    {
        DMesh3Builder builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(meshFile, ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0)
            return null;
        DMesh3 a = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i)
            MeshEditor.Append(a, builder.Meshes[i]);
        return a;
    }
}
