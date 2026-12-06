// Black-box driver of meshoptimizer (https://github.com/zeux/meshoptimizer, MIT) for the Remesh 2.0 reference comparison
// (benchmarks/Remesh2Reference, workflow remesh2-reference). It calls the public API of meshoptimizer.h only (meshopt_simplify,
// meshopt_simplifySloppy) and writes the result as OBJ. The source of meshoptimizer is not read for its algorithms and nothing of it
// is copied here. Positions are float (the library's input type): the double coordinates of the input are rounded to float first.
//
// Usage: meshopt_driver in.obj out.obj <simplify|sloppy> <fraction of the input's triangles>
//        meshopt_driver in.obj out.obj error <absolute error>   meshopt_simplify with no count target: as far as the error allows
//        (the error limit of the library is relative to the mesh extent, meshopt_simplifyScale; the absolute value is divided by it)
// Prints one JSON line: tool, mode, ms (the call alone), triangles, error (the library's result_error, relative to the mesh extent).
#include "meshoptimizer.h"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

static bool ReadObj(const char* path, std::vector<float>& pos, std::vector<unsigned int>& idx, std::string& error) {
    std::ifstream in(path);
    if (!in) { error = "cannot open input"; return false; }
    std::string line;
    while (std::getline(in, line)) {
        if (line.compare(0, 2, "v ") == 0) {
            std::istringstream s(line.substr(2));
            double x, y, z;
            if (!(s >> x >> y >> z)) { error = "bad vertex"; return false; }
            pos.push_back((float)x); pos.push_back((float)y); pos.push_back((float)z);
        } else if (line.compare(0, 2, "f ") == 0) {
            std::istringstream s(line.substr(2));
            std::vector<unsigned int> c;
            std::string tok;
            while (s >> tok) {
                long v = std::strtol(tok.c_str(), nullptr, 10);
                if (v < 1) { error = "bad face index"; return false; }
                c.push_back((unsigned int)(v - 1));
            }
            if (c.size() < 3) { error = "face with fewer than 3 corners"; return false; }
            for (size_t k = 1; k + 1 < c.size(); ++k) { idx.push_back(c[0]); idx.push_back(c[k]); idx.push_back(c[k + 1]); }
        }
    }
    return true;
}

int main(int argc, char** argv) {
    if (argc < 5) { std::fprintf(stderr, "usage: meshopt_driver in.obj out.obj <simplify|sloppy> <fraction>\n"); return 1; }
    std::string mode = argv[3];
    double fraction = std::atof(argv[4]);
    std::vector<float> pos;
    std::vector<unsigned int> idx;
    std::string error;
    if (!ReadObj(argv[1], pos, idx, error)) {
        std::printf("{\"tool\":\"meshopt\",\"mode\":\"%s\",\"status\":\"invalid_input\",\"error\":\"%s\"}\n", mode.c_str(), error.c_str());
        return 0;
    }
    size_t vertexCount = pos.size() / 3;
    size_t target = (size_t)(fraction * (double)idx.size() / 3.0 + 0.5) * 3;
    if (target < 12) target = 12;
    float targetError = 1.0f;
    if (mode == "error") {
        // the error-bounded mode: fraction is the absolute error; the library's limit is relative to the extent of the mesh
        float scale = meshopt_simplifyScale(pos.data(), vertexCount, sizeof(float) * 3);
        targetError = scale > 0 ? (float)(fraction / (double)scale) : 1.0f;
        target = 0;
    }
    std::vector<unsigned int> out(idx.size());
    float resultError = 0;
    auto t0 = std::chrono::steady_clock::now();
    size_t n;
    if (mode == "sloppy")
        n = meshopt_simplifySloppy(out.data(), idx.data(), idx.size(), pos.data(), vertexCount, sizeof(float) * 3, target, 1.0f, &resultError);
    else
        n = meshopt_simplify(out.data(), idx.data(), idx.size(), pos.data(), vertexCount, sizeof(float) * 3, target, targetError, 0, &resultError);
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    out.resize(n);
    // the used vertices, in order of first use
    std::vector<int> remap(vertexCount, -1);
    std::vector<unsigned int> used;
    for (unsigned int& i : out) {
        if (remap[i] < 0) { remap[i] = (int)used.size(); used.push_back(i); }
        i = (unsigned int)remap[i];
    }
    FILE* f = std::fopen(argv[2], "w");
    if (!f) { std::printf("{\"tool\":\"meshopt\",\"mode\":\"%s\",\"status\":\"cannot_write\"}\n", mode.c_str()); return 0; }
    for (unsigned int v : used) std::fprintf(f, "v %.9g %.9g %.9g\n", pos[3 * v], pos[3 * v + 1], pos[3 * v + 2]);
    for (size_t k = 0; k + 2 < out.size(); k += 3) std::fprintf(f, "f %u %u %u\n", out[k] + 1, out[k + 1] + 1, out[k + 2] + 1);
    std::fclose(f);
    std::printf("{\"tool\":\"meshopt\",\"mode\":\"%s\",\"status\":\"ok\",\"ms\":%.3f,\"triangles\":%zu,\"error\":%.6g}\n", mode.c_str(), ms, n / 3, (double)resultError);
    return 0;
}
