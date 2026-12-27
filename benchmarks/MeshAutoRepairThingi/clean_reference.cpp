// The input of a repair as the judge should compare with it (#4098): the judge asks the winding number of the file as stored, and that misleads where triangles are stored more than once
// facing the same way (half-open places count as solid) or where neighbours face opposite ways (a solid counts less than 1). usage: clean_reference <in.g3ar> <out.g3ar>
// Corners are one where their positions are equal. Dropped: every further copy that faces the same way. Turned: in each part whose edges with two triangles allow one direction for all, the
// triangles of the smaller area, so that neighbours agree. A part that allows none stays as it is. Prints both counts. Shares no code with geometry3Sharp.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <numeric>
#include <set>
#include <vector>

typedef std::array<double, 3> P;
typedef std::array<int32_t, 3> T;

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    FILE* f = std::fopen(argv[1], "rb");
    if (!f) return 3;
    char head[8];
    int32_t n = 0, m = 0;
    if (std::fread(head, 1, 8, f) != 8 || std::memcmp(head, "G3AR", 4) != 0 || std::fread(&n, 4, 1, f) != 1 || std::fread(&m, 4, 1, f) != 1 || n < 0 || m < 0) return 3;
    std::vector<P> v(n);
    std::vector<T> t(m);
    if (std::fread(v.data(), 24, n, f) != size_t(n) || std::fread(t.data(), 12, m, f) != size_t(m)) return 3;
    std::fclose(f);
    for (const T& x : t) for (int k : x) if (k < 0 || k >= n) return 3;

    std::vector<int> order(n), at(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return v[a] < v[b]; });
    for (int i = 0, id = 0; i < n; ++i) {
        if (i > 0 && !(v[order[i]] == v[order[i - 1]])) ++id;       // (-0 equals 0)
        at[order[i]] = id;
    }
    std::set<T> seen;
    std::vector<T> kept, place;
    int copies = 0;
    for (const T& x : t) {
        T p = {at[x[0]], at[x[1]], at[x[2]]};
        if (p[0] == p[1] || p[1] == p[2] || p[2] == p[0]) { kept.push_back(x); place.push_back({-1, -1, -1}); continue; }
        T c = p;
        std::rotate(c.begin(), std::min_element(c.begin(), c.end()), c.end());
        if (!seen.insert(c).second) { ++copies; continue; }
        kept.push_back(x);
        place.push_back(p);
    }

    std::map<std::pair<int, int>, std::vector<std::pair<int, bool>>> edges;     // (triangle, does it run from the smaller corner?)
    for (size_t i = 0; i < kept.size(); ++i)
        if (place[i][0] >= 0)
            for (int j = 0; j < 3; ++j) {
                int a = place[i][j], b = place[i][(j + 1) % 3];
                edges[{std::min(a, b), std::max(a, b)}].push_back({int(i), a < b});
            }
    std::vector<std::vector<std::pair<int, bool>>> next(kept.size());           // (neighbour, does it face the other way?)
    for (const auto& e : edges)
        if (e.second.size() == 2) {
            const auto &a = e.second[0], &b = e.second[1];
            next[a.first].push_back({b.first, a.second == b.second});
            next[b.first].push_back({a.first, a.second == b.second});
        }
    auto area = [&](const T& x) {
        const P &a = v[x[0]], &b = v[x[1]], &c = v[x[2]];
        double p[3], q[3];
        for (int k = 0; k < 3; ++k) { p[k] = b[k] - a[k]; q[k] = c[k] - a[k]; }
        double x0 = p[1] * q[2] - p[2] * q[1], y0 = p[2] * q[0] - p[0] * q[2], z0 = p[0] * q[1] - p[1] * q[0];
        return 0.5 * std::sqrt(x0 * x0 + y0 * y0 + z0 * z0);
    };
    std::vector<int> side(kept.size(), -1);
    int turned = 0;
    for (size_t s = 0; s < kept.size(); ++s) {
        if (side[s] >= 0) continue;
        std::vector<int> part(1, int(s));
        side[s] = 0;
        bool one = true;
        for (size_t i = 0; i < part.size(); ++i)
            for (const auto& o : next[part[i]]) {
                int want = side[part[i]] ^ (o.second ? 1 : 0);
                if (side[o.first] < 0) { side[o.first] = want; part.push_back(o.first); }
                else if (side[o.first] != want) one = false;
            }
        if (!one) continue;
        double sum[2] = {0, 0};
        for (int i : part) sum[side[i]] += area(kept[i]);
        int less = sum[1] <= sum[0] ? 1 : 0;
        for (int i : part) if (side[i] == less) { std::swap(kept[i][1], kept[i][2]); ++turned; }
    }
    f = std::fopen(argv[2], "wb");
    if (!f) return 4;
    m = int32_t(kept.size());
    bool ok = std::fwrite(head, 1, 8, f) == 8 && std::fwrite(&n, 4, 1, f) == 1 && std::fwrite(&m, 4, 1, f) == 1 && std::fwrite(v.data(), 24, n, f) == size_t(n) && std::fwrite(kept.data(), 12, m, f) == size_t(m);
    if (std::fclose(f) != 0 || !ok) return 4;
    std::printf("{\"copies\":%d,\"turned\":%d}\n", copies, turned);
    return 0;
}
