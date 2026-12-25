# Lignite demo: surface textures

Status: implemented in `demos/LigniteDesktop` (Windows only for the UI; the loaders and their tests run everywhere).

## What it does

- **Untouched ground** shows a real aerial photo: the NRW digital orthophotos (DOP, 10 cm, dl-de/zero-2-0), draped by world position. Where the simulation cut or filled (|ΔZ| above 5 cm against the original DGM, or the cut flag), the photo fades out, because it shows the old state there.
- **Strata, dug faces, dumped spoil** get the grain of CC0 colour maps (ambientCG): sand, gravel, soil, clay, coal, chosen by the same depth classes as the existing strata colours. The map is divided by its own mean, so the strata colour is kept and only the detail is added.
- **Triplanar** sampling in the existing terrain and cut-atlas shaders: no UV maps are needed on the dug meshes, which change with every cut. Two scales (about 2.5 m and 17 m per repeat) hide the tiling; the grain fades out beyond 500 to 2000 m.
- The checkbox "Surface textures" switches both off (procedural colours); `G3_LIGNITE_TEXTURES=0` skips the downloads. Diagnostic view modes (cut/fill, slope, deposit) never use textures.

## Data and cost

- DOP tiles are 1 km, JPEG 2000, about 33 MB each. Only a reduced resolution (3 halvings below the original; the level count is read from the codestream header, 8 in the checked tile, so 1250 px, 0.8 m) is decoded; a tile whose decode is outside 600 to 3000 px is refused (about 1.7 s a tile), resampled to 1024², and kept as a 3 MB gzip file in `%LOCALAPPDATA%/G3Lignite/nrw_dop`. The first run of a 6 x 6 km block downloads about 1.2 GB once; the JPEG 2000 files are not kept.
- At most 8 x 8 tiles (centred) get a photo: 4 MB per tile on the GPU plus mips (about 350 MB at the cap, 190 MB for the 6 km block). Outside the window, and for tiles that fail, the procedural colours stay.
- Each CC0 map is one fixed ambientCG asset (`SurfaceMaterialStore.Slots`), downloaded as its 1K JPG zip at first use, cached with a source note and reused offline; a cached map of another asset is replaced. Keyword search is not used: the most popular hit for soil was a hazard sign. A slot that cannot be fetched keeps the procedural colour.

## Limits (open)

- Failed tiles are retried after a day (marker file). Uploads and JPEG decoding of the materials run on the UI thread (one hitch when the data arrives, not per frame). Loading another terrain source (GeoTIFF, Copernicus) drops the photo; only the NRW download path reloads it. The downloads cannot be cancelled and follow redirects.

- The photo has its own shadows and was taken at another date than the DGM; at steep faces the two can disagree by a few metres.
- Tile seams are clamped to texel centres (no blending between tiles).
- The shader could only be syntax-checked off Windows (glslang HLSL front end); a look at the result on Windows is the acceptance check.
- No normal or roughness maps yet (colour only).
