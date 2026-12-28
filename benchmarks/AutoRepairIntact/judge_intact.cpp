// Judge of "no intact file gets worse" (#3423): the input, the result of MeshAutoRepair without the cleanup and with it.
// Shares no code with the library: everything is MeshAutoRepairThingi's judge, included here with its main renamed.
#define main judge_autorepair_main
#include "../MeshAutoRepairThingi/judge_autorepair.cpp"
#undef main

static void report(const char* name, const MeshReport& r) {
    std::printf("\"%s\":{\"tris\":%d,\"finite\":%s,\"boundary\":%d,\"nonmanifold\":%d,\"inconsistent\":%d,\"bowtie\":%d,\"inverted\":%d,\"si\":%d,\"degen\":%d,\"parts\":%d,\"volume\":%.17g}", name,
                r.n_tris, r.all_finite && r.valid_indices ? "true" : "false", r.boundary_edges, r.non_manifold_edges, r.inconsistent_edges, r.bowtie_vertices,
                r.outer_inverted_components, r.exact_si_pairs, r.degen_tris, r.comp_count, r.signed_volume);
}

int main(int argc, char** argv) {
    if (argc != 4) {
        std::fprintf(stderr, "usage: judge_intact <in.g3ar> <off.g3ar> <on.g3ar>\n");
        return 2;
    }
    Mesh In, Off, On;
    std::string err;
    if (!read_g3ar(argv[1], In, err) || !read_g3ar(argv[2], Off, err) || !read_g3ar(argv[3], On, err)) {
        std::fprintf(stderr, "read error: %s\n", err.c_str());
        return 3;
    }
    MeshReport ri = analyze_mesh(In, 1000), ro = analyze_mesh(Off, 1000), rn = analyze_mesh(On, 1000);
    TriBvh bin, boff, bon;
    bin.build(In);
    boff.build(Off);
    bon.build(On);
    const double d = ri.diag > 0 ? ri.diag : 1;
    std::printf("{");
    report("in", ri);
    std::printf(",");
    report("off", ro);
    std::printf(",");
    report("on", rn);
    std::printf(",\"off_to_on\":%.17g,\"on_to_off\":%.17g,\"in_to_off\":%.17g,\"in_to_on\":%.17g}\n", directed_hausdorff_bvh(Off, bon) / d,
                directed_hausdorff_bvh(On, boff) / d, directed_hausdorff_bvh(In, boff) / d, directed_hausdorff_bvh(In, bon) / d);
    return 0;
}
