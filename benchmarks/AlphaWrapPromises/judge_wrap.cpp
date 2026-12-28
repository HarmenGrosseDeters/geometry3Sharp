// Judge of the promises of MeshAlphaWrap (#3494). Shares no code with the library: the exact predicates, topology, BVH and
// winding number are those of MeshAutoRepairThingi's judge, included here with its main renamed.
#define main judge_autorepair_main
#include "../MeshAutoRepairThingi/judge_autorepair.cpp"
#undef main

#include <random>

namespace {

int find_root(std::vector<int>& p, int i) {
    while (p[i] != i) i = p[i] = p[p[i]];
    return i;
}

// one vertex of every connected part of the triangles (parts joined by vertex ids), at most cap, evenly over the parts
std::vector<int> part_vertices(const Mesh& M, size_t cap) {
    std::vector<int> p(M.V.size());
    std::iota(p.begin(), p.end(), 0);
    for (const Tri& t : M.F) {
        p[find_root(p, t.a)] = find_root(p, t.b);
        p[find_root(p, t.b)] = find_root(p, t.c);
    }
    std::vector<int> reps;
    std::vector<char> seen(M.V.size(), 0);
    for (const Tri& t : M.F) {
        int r = find_root(p, t.a);
        if (!seen[r]) { seen[r] = 1; reps.push_back(t.a); }
    }
    if (reps.size() <= cap) return reps;
    std::vector<int> some;
    for (size_t i = 0; i < cap; ++i) some.push_back(reps[i * reps.size() / cap]);
    return some;
}

}

int main(int argc, char** argv) {
    if (argc != 5) {
        std::fprintf(stderr, "usage: judge_wrap <in.g3ar> <wrap.g3ar> <alpha> <offset>\n");
        return 2;
    }
    Mesh In, Out;
    std::string err;
    if (!read_g3ar(argv[1], In, err) || !read_g3ar(argv[2], Out, err)) {
        std::fprintf(stderr, "read error: %s\n", err.c_str());
        return 3;
    }
    const double alpha = std::atof(argv[3]), offset = std::atof(argv[4]);

    MeshReport ri = analyze_mesh(In, 1000);
    MeshReport ro = analyze_mesh(Out);
    TriBvh bin, bout;
    bin.build(In);
    bout.build(Out);

    // triangles of the input that touch or cross the wrap (exact)
    Mesh C;
    C.V = Out.V;
    C.V.insert(C.V.end(), In.V.begin(), In.V.end());
    const int shift = static_cast<int>(Out.V.size());
    std::vector<long> touch(worker_count(), 0);
    parallel_for(In.F.size(), 64, [&](size_t i, int w) {
        const Tri& t = In.F[i];
        if (t.a == t.b || t.b == t.c || t.c == t.a || !(ri.tri_areas[i] > 0)) return;   // (their corners: the winding and offset checks)
        Tri moved{t.a + shift, t.b + shift, t.c + shift};
        std::vector<int> cand;
        bout.query_overlap(tri_box(In, static_cast<int>(i)), cand);
        for (int j : cand)
            if (tri_tri_improper_intersect(C, moved, Out.F[j])) { ++touch[w]; break; }
    });
    const long touching = std::accumulate(touch.begin(), touch.end(), 0L);

    // one vertex of every part is inside the wrap
    std::vector<int> reps = part_vertices(In, 2000);
    std::vector<char> outside(reps.size(), 0);
    parallel_for(reps.size(), 4, [&](size_t i, int) {
        double w = mesh_winding_number(Out, In.V[reps[i]]);
        outside[i] = !(w > 0.5 && w < 1.5);
    });
    const long parts_outside = std::count(outside.begin(), outside.end(), 1);

    // wrap vertices keep the offset; sampled wrap points stay near the input
    std::vector<double> nearest(worker_count(), std::numeric_limits<double>::infinity()), farthest(worker_count(), 0.0);
    parallel_for(Out.V.size(), 256, [&](size_t i, int w) {
        double d2 = bin.nearest_dist2(Out.V[i]);
        nearest[w] = std::min(nearest[w], d2);
        farthest[w] = std::max(farthest[w], d2);
    });
    long big_tris = 0;   // circumradius above alpha: only these can reach beyond offset + alpha
    for (const Tri& t : Out.F) {
        const Vec3 a = Out.V[t.a], u = Out.V[t.b] - a, v = Out.V[t.c] - a, d = v - u;
        const Vec3 n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
        const double r2 = norm2(u) * norm2(v) * norm2(d) / (4.0 * norm2(n));
        big_tris += !(r2 <= 1.0201 * alpha * alpha);
    }
    const double max_offset_ratio = std::sqrt(*std::max_element(farthest.begin(), farthest.end())) / offset;
    const double min_offset_ratio = std::sqrt(*std::min_element(nearest.begin(), nearest.end())) / offset;
    const double far_ratio = directed_hausdorff_bvh(Out, bin) / (offset + alpha);

    // solid of the input outside the wrap
    std::mt19937_64 rng(7);
    Box3 b = ri.bbox;
    std::vector<Vec3> pts(3000);
    for (auto& q : pts) {
        auto u = [&](int k) { return b.lo[k] + (b.hi[k] - b.lo[k]) * (static_cast<double>(rng() >> 11) / 9007199254740992.0); };
        q.x = u(0); q.y = u(1); q.z = u(2);
    }
    std::vector<char> solid(pts.size(), 0), lost(pts.size(), 0);
    parallel_for(pts.size(), 8, [&](size_t i, int) {
        if (std::fabs(mesh_winding_number(In, pts[i])) > 0.6) {
            solid[i] = 1;
            lost[i] = std::fabs(mesh_winding_number(Out, pts[i])) < 0.5;
        }
    });

    std::printf("{\"in_tris\":%d,\"in_boundary\":%d,\"in_nonmanifold\":%d,\"in_inconsistent\":%d,\"in_si\":%d,\"in_degen\":%d,", ri.n_tris,
                ri.boundary_edges, ri.non_manifold_edges, ri.inconsistent_edges, ri.exact_si_pairs, ri.degen_tris);
    std::printf("\"out_tris\":%d,\"finite\":%s,\"boundary\":%d,\"nonmanifold\":%d,\"bowtie\":%d,\"inconsistent\":%d,\"inverted\":%d,\"cavities\":%d,", ro.n_tris,
                ro.all_finite && ro.valid_indices ? "true" : "false", ro.boundary_edges, ro.non_manifold_edges, ro.bowtie_vertices, ro.inconsistent_edges,
                ro.outer_inverted_components, ro.cavity_components);
    std::printf("\"si_pairs\":%d,\"out_degen\":%d,\"dup_vertex_tris\":%d,\"volume\":%.17g,\"touching\":%ld,\"parts_outside\":%ld,\"parts\":%zu,", ro.exact_si_pairs,
                ro.degen_tris, ro.duplicate_vertex_tris, ro.signed_volume, touching, parts_outside, reps.size());
    std::printf("\"max_offset_ratio\":%.17g,\"big_tris\":%ld,", max_offset_ratio, big_tris);
    std::printf("\"min_offset_ratio\":%.17g,\"far_ratio\":%.17g,\"solid_points\":%ld,\"lost_points\":%ld}\n", min_offset_ratio, far_ratio,
                static_cast<long>(std::count(solid.begin(), solid.end(), 1)), static_cast<long>(std::count(lost.begin(), lost.end(), 1)));
    return 0;
}
