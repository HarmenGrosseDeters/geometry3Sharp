// Black-box reference for the Reducer (#2229): meshoptimizer (MIT) meshopt_simplify, public API only (meshoptimizer.h). Not part of the library, built on the runner.
// Usage: meshopt_simplify <in.obj> <out_faces.txt> <target_triangles> [target_error]
// The tool reads the OBJ vertices and triangles, simplifies the index buffer and writes the remaining triangles as lines "a b c" of 0 based indices into the INPUT
// vertices (meshoptimizer collapses to existing vertices and does not move them; the judge takes the double precision positions from its own copy of the input).
// It also prints "mo_ms <milliseconds of meshopt_simplify>" and "mo_error <relative error reported by the library>".
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "meshoptimizer.h"

int main(int argc, char** argv)
{
    if (argc < 4) { std::cerr << "usage: meshopt_simplify in.obj out_faces.txt target_triangles [target_error]\n"; return 1; }
    try {
        std::ifstream in(argv[1]);
        if (!in) { std::cerr << "cannot read input\n"; return 2; }
        std::vector<float> pos;
        std::vector<unsigned int> idx;
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream ls(line);
            std::string tag; ls >> tag;
            if (tag == "v") { double x, y, z; ls >> x >> y >> z; pos.push_back((float)x); pos.push_back((float)y); pos.push_back((float)z); }
            else if (tag == "f") {
                unsigned int f[3]; std::string tok;
                for (int i = 0; i < 3; ++i) { ls >> tok; f[i] = (unsigned int)(std::atoi(tok.c_str()) - 1); }
                idx.push_back(f[0]); idx.push_back(f[1]); idx.push_back(f[2]);
            }
        }
        size_t target = (size_t)std::atoll(argv[3]) * 3;
        float targetError = argc > 4 ? (float)std::atof(argv[4]) : 1e-1f;
        std::vector<unsigned int> out(idx.size());
        float err = 0.f;
        auto t0 = std::chrono::steady_clock::now();
        size_t n = meshopt_simplify(out.data(), idx.data(), idx.size(), pos.data(), pos.size() / 3, sizeof(float) * 3, target, targetError, 0, &err);
        auto t1 = std::chrono::steady_clock::now();
        std::ofstream o(argv[2]);
        for (size_t i = 0; i + 2 < n; i += 3) o << out[i] << " " << out[i + 1] << " " << out[i + 2] << "\n";
        if (!o) { std::cerr << "write failed\n"; return 3; }
        std::cout << "mo_ms " << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << "\n";
        std::cout << "mo_us " << std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count() << "\n";
        std::cout << "mo_error " << err << "\n";
        std::cout << "mo_scale " << meshopt_simplifyScale(pos.data(), pos.size() / 3, sizeof(float) * 3) << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "meshopt error: " << e.what() << "\n";
        return 4;
    }
}
