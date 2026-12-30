// Counts surface that a file stores twice, slightly shifted, or in two layers that lie on each other (#4680, branch only). Uses the reader and the search tree of judge_autorepair.cpp.
// From points on the surface it looks along the normal, both ways, up to 0.5 % of the diagonal of the file. In a sound solid the next surface on such a way always faces the other
// way (the back of a thin wall or the next wall across a gap). A next surface that faces the SAME way is therefore a second layer: a copy, an open skin or two bodies that nearly
// share a face. A next surface that faces the other way is only counted (`thin`): thin walls look like that, and so does a copy with turned faces.
//   double_layers FILE [points.txt [without_inner_copy.g3ar]]      -> one JSON line; points.txt gets x y z, the kind and the place of every point that has one
#define main judge_main
#include "judge_autorepair.cpp"
#undef main

static const double GAP = 0.005, SAME = 1e-6, COS = 0.966;       // (shares of the diagonal; 15 degrees)

struct Sample { Vec3 p; int tri; double area, gap; int kind; int side = 0; };   // kind: 0 none, 1 other layer, both parts closed, 2 other layer, one part open, 3 copy (the same triangle, every corner moved a little), 4 at the same place, 5 thin

int main(int argc, char** argv) {
    Mesh R, M; std::string err;
    if (argc < 2 || !read_g3ar(argv[1], R, err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 3; }
    std::map<std::tuple<double, double, double>, int> at;
    std::vector<int> id(R.V.size(), -1);
    for (const Tri& t : R.F) {
        int q[3] = {t.a, t.b, t.c};
        for (int& v : q) {
            const Vec3& p = R.V[v];
            if (id[v] < 0) { auto it = at.emplace(std::make_tuple(p.x + 0.0, p.y + 0.0, p.z + 0.0), static_cast<int>(M.V.size())); if (it.second) M.V.push_back(p); id[v] = it.first->second; }
            v = id[v];
        }
        if (q[0] != q[1] && q[1] != q[2] && q[2] != q[0] && norm2(cross(M.V[q[1]] - M.V[q[0]], M.V[q[2]] - M.V[q[0]])) > 0.0) M.F.push_back({q[0], q[1], q[2]});
    }
    if (M.F.empty()) { std::printf("{\"tris\":0}\n"); return 0; }
    Box3 box; TriBvh tree; tree.build(M); box = tree.nodes[0].box;
    const double d = box.diag(); const int n = static_cast<int>(M.F.size());
    // parts: joined over shared vertices; open if an edge has one triangle
    std::vector<int> up(M.V.size()); std::iota(up.begin(), up.end(), 0);
    auto top = [&](int v) { while (up[v] != v) v = up[v] = up[up[v]]; return v; };
    std::map<std::pair<int, int>, int> edges;
    for (const Tri& t : M.F) { up[top(t.a)] = top(t.b); up[top(t.b)] = top(t.c); int q[3] = {t.a, t.b, t.c}; for (int i = 0; i < 3; ++i) edges[std::minmax(q[i], q[(i + 1) % 3])]++; }
    std::set<int> open; for (auto& e : edges) if (e.second == 1) open.insert(top(e.first.first));
    std::vector<int> part(n); std::vector<Vec3> nor(n); double area = 0.0; std::vector<double> ar(n);
    for (int t = 0; t < n; ++t) { const Tri& f = M.F[t]; Vec3 c = cross(M.V[f.b] - M.V[f.a], M.V[f.c] - M.V[f.a]); double l = norm(c); nor[t] = c * (1.0 / l); ar[t] = l / 2; area += ar[t]; part[t] = top(f.a); }
    std::vector<Sample> S;
    for (int t = 0; t < n; ++t) {
        const Tri& f = M.F[t]; int k = std::min(120, 1 + static_cast<int>(std::sqrt(200000.0 * ar[t] / area)));
        for (int i = 0; i < k; ++i) for (int j = 0; j < k - i; ++j) for (int u = 0; u < (i + j < k - 1 ? 2 : 1); ++u) {
            double a = (i + (u ? 2 : 1) / 3.0) / k, b = (j + (u ? 2 : 1) / 3.0) / k;
            S.push_back({M.V[f.a] * (1 - a - b) + M.V[f.b] * a + M.V[f.c] * b, t, ar[t] / (k * k), 0.0, 0});
        }
    }
    parallel_for(S.size(), 256, [&](size_t i, int) {
        Sample& s = S[i]; const Tri& f = M.F[s.tri]; std::vector<std::pair<double, int>> h;
        for (int way = -1; way <= 1; way += 2) {
            h.clear(); Vec3 dir = nor[s.tri] * way; tree.ray_hits(s.p - dir * (SAME * d), dir, nullptr, &h);
            std::sort(h.begin(), h.end());
            for (auto& x : h) {
                double g = x.first - SAME * d; const Tri& o = M.F[x.second];
                if (g > GAP * d) break;
                if (x.second == s.tri) continue;
                if (std::fabs(g) <= SAME * d) { if (std::fabs(dot(nor[s.tri], nor[x.second])) > COS && !s.kind) s.kind = 4; continue; }
                double c = dot(nor[s.tri], nor[x.second]);
                bool touch = false; for (int v : {f.a, f.b, f.c}) touch |= v == o.a || v == o.b || v == o.c;
                if (touch) break;
                int kind = 0;
                if (c > COS) {
                    kind = open.count(part[s.tri]) || open.count(part[x.second]) ? 2 : 1;
                    int q[3] = {o.a, o.b, o.c};
                    for (int r = 0; r < 3; ++r) {
                        Vec3 e0 = M.V[q[r]] - M.V[f.a], e1 = M.V[q[(r + 1) % 3]] - M.V[f.b], e2 = M.V[q[(r + 2) % 3]] - M.V[f.c];
                        double way3 = std::max({norm(e0), norm(e1), norm(e2)}), edge = std::min({norm(M.V[f.b] - M.V[f.a]), norm(M.V[f.c] - M.V[f.b]), norm(M.V[f.a] - M.V[f.c])});
                        if (way3 < 3.0 * g + SAME * d && way3 < 0.5 * edge) kind = 3;
                    }
                } else if (c < -COS) kind = 5;
                if (kind && (s.kind == 0 || s.kind > 3 || kind == 3)) { if (!(kind == 5 && s.kind)) { s.kind = kind; s.gap = g / d; s.side = way; } }
                break;
            }
        }
    });
    // places: connected triangles with points of the kind; size is the box of these points, as a share of the diagonal
    std::printf("{\"tris\":%d,\"diag\":%.6g,\"open_parts\":%zu", n, d, open.size());
    const char* name[] = {"layer", "flush", "skin", "copy", "same", "thin"};
    for (int kind = 0; kind <= 5; ++kind) {               // 0: every second layer (1, 2 and 3 together)
        auto is = [&](const Sample& s) { return kind ? s.kind == kind : s.kind >= 1 && s.kind <= 3; };
        std::vector<char> on(n, 0); double sum = 0.0; std::vector<double> gaps;
        for (Sample& s : S) if (is(s)) { on[s.tri] = 1; sum += s.area; gaps.push_back(s.gap); }
        std::iota(up.begin(), up.end(), 0);
        for (int t = 0; t < n; ++t) if (on[t]) { up[top(M.F[t].a)] = top(M.F[t].b); up[top(M.F[t].b)] = top(M.F[t].c); }
        std::map<int, std::pair<std::array<double, 6>, double>> B;
        for (Sample& s : S) if (is(s)) {
            auto it = B.emplace(top(M.F[s.tri].a), std::make_pair(std::array<double, 6>{1e300, 1e300, 1e300, -1e300, -1e300, -1e300}, 0.0)).first; auto& b = it->second.first; double p[3] = {s.p.x, s.p.y, s.p.z};
            for (int i = 0; i < 3; ++i) { b[i] = std::min(b[i], p[i]); b[i + 3] = std::max(b[i + 3], p[i]); }
            it->second.second += s.area;
        }
        double big = 0.0, big_area = 0.0; int count = 0;
        for (auto& b : B) { auto& q = b.second.first; double l = norm(Vec3{q[3] - q[0], q[4] - q[1], q[5] - q[2]}) / d; count += l >= 0.05; if (l > big) { big = l; big_area = b.second.second / area; } }
        std::sort(gaps.begin(), gaps.end());
        std::printf(",\"%s\":{\"share\":%.4f,\"place\":%.4f,\"place_share\":%.4f,\"places\":%d,\"gap\":%.6f}", name[kind], sum / area, big, big_area, count, gaps.empty() ? 0.0 : gaps[gaps.size() / 2]);
        if (kind == 0 && argc > 2) { std::ofstream w(argv[2]); w.precision(17); for (Sample& s : S) if (s.kind) w << s.p.x << ' ' << s.p.y << ' ' << s.p.z << ' ' << s.kind << ' ' << top(M.F[s.tri].a) << '\n'; }
    }
    std::printf("}\n");
    if (argc > 3) {         // the file without the inner copy: triangles whose points mostly have their copy on the outer side
        std::vector<double> in(n, 0.0), whole(n, 0.0);
        for (Sample& s : S) { whole[s.tri] += s.area; if (s.kind == 3 && s.side > 0) in[s.tri] += s.area; }
        std::vector<Tri> F; for (int t = 0; t < n; ++t) if (2.0 * in[t] < whole[t]) F.push_back(M.F[t]);
        std::ofstream w(argv[3], std::ios::binary); uint32_t ver = 1; int32_t nv = static_cast<int32_t>(M.V.size()), nt = static_cast<int32_t>(F.size());
        w.write("G3AR", 4); w.write(reinterpret_cast<char*>(&ver), 4); w.write(reinterpret_cast<char*>(&nv), 4); w.write(reinterpret_cast<char*>(&nt), 4);
        w.write(reinterpret_cast<const char*>(M.V.data()), static_cast<std::streamsize>(nv) * 24); w.write(reinterpret_cast<const char*>(F.data()), static_cast<std::streamsize>(nt) * 12);
    }
    return 0;
}
