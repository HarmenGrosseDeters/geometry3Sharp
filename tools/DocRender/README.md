# DocRender

Pure-C# deterministic visual renderer and snippet synchronizer for documentation guides, tutorials, and showcase examples. Zero external NuGet or native imaging dependencies.

## Usage

```bash
# List available render scenes
dotnet run --project tools/DocRender -c Release -- --list

# Run self-tests for snippet sync and deterministic PNG rendering
dotnet run --project tools/DocRender -c Release -- --self-test

# Render one scene or all scenes to PNG assets under docs/guides/
dotnet run --project tools/DocRender -c Release -- --render all

# Pull snippet markers from docs/examples/*.cs into Markdown <!-- snippet: ... --> blocks
dotnet run --project tools/DocRender -c Release -- --sync-snippets docs/guides/tutorials/01-mesh-creation-and-queries.md

# Verify every csharp fence matches its tested source verbatim
dotnet run --project tools/DocRender -c Release -- --check-snippets docs/guides/tutorials/01-mesh-creation-and-queries.md
```

## Architecture

- [MeshPngRenderer.cs](MeshPngRenderer.cs): Z-buffered orthographic software rasterizer with two-light Lambertian shading, crease/boundary edge overlay, polygon-mesh wireframe support (`DPolyMesh`), cutaway tetrahedral visualization (`TetMesh3`), polyline overlays, and compressed 24-bit RGB PNG output via `System.IO.Compression.ZLibStream`.
- [SnippetSync.cs](SnippetSync.cs): Extracts `// <snippet:id>` blocks from compiled `docs/examples/*.cs` sources and synchronizes `<!-- snippet: File.cs#id -->` blocks in Markdown.
- `Scenes/*.cs`: Self-contained `IDocRenderScene` implementations discovered automatically by reflection.
