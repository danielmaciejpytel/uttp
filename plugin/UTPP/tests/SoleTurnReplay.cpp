#define _CRT_SECURE_NO_WARNINGS
// Runs the law of the soles (src/mm/SoleTurn.hpp) over recorded toes and prints the turns; nothing is judged here.
//
// usage: SoleTurnReplay <body 0|1> <angle[/flat angle/tip cm]> <ground 0|1> <rows in> <turns out>
//   ground 1 = the flat level z = 0 is traced under both feet in every frame, 0 = no trace
//   rows: seconds, then per foot (left, right) the model rotation x y z w and place x y z (m) of the toe, 15 numbers per line
//   turns: per row the turn of the left and of the right toe, deg
#include "../src/mm/SoleTurn.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace st = utpp::mm::soleturn;

int main(int argc, char** argv)
{
    std::FILE* const in = argc == 6 ? std::fopen(argv[4], "r") : nullptr;
    std::FILE* const out = in ? std::fopen(argv[5], "w") : nullptr;
    if (!out)
    {
        std::printf("usage: SoleTurnReplay <body 0|1> <angle[/flat angle/tip cm]> <ground 0|1> <rows in> <turns out>\n");
        return 2;
    }
    const int body = std::atoi(argv[1]) == 1 ? 1 : 0;
    st::Shoe shoe;
    std::sscanf(argv[2], "%f/%f/%f", &shoe.angle, &shoe.flat, &shoe.tipCm);
    const bool ground = std::atoi(argv[3]) == 1;
    // a leg of three bones per foot: the foot and the heel lie in the origin, the toe has the recorded place
    st::Bones bones;
    bones.count = 6, bones.ok = 1;
    for (int s = 0; s < 2; ++s)
    {
        bones.depth[s] = 3;
        for (int b = 0; b < 3; ++b)
            bones.chain[s][b] = 3 * s + b;
    }
    const st::Plane level[2] = {{.known = 1}, {.known = 1}};
    st::Memory memory;
    double last = 0.0, v[15];
    float before[2] = {};
    std::vector<float> closing;
    float opening = 0.0f;
    size_t rows = 0, refused = 0, views = 0;
    for (;;)
    {
        int got = 0;
        while (got < 15 && std::fscanf(in, "%lf", &v[got]) == 1)
            ++got;
        if (got < 15)
            break;
        float records[6 * 12] = {};
        for (int b = 0; b < 6; ++b)
            records[b * 12 + 7] = 1.0f, records[b * 12 + 8] = records[b * 12 + 9] = records[b * 12 + 10] = 1.0f;
        for (int s = 0; s < 2; ++s)
        {
            float* const r = records + (3 * s + 2) * 12;
            for (int i = 0; i < 4; ++i)
                r[4 + i] = float(v[1 + s * 7 + i]);
            for (int i = 0; i < 3; ++i)
                r[i] = float(v[5 + s * 7 + i]);
        }
        const double gap = v[0] - last;
        if (rows == 0 || !(gap >= 0.0 && gap <= st::kNewViewSeconds))
            memory = {}, ++views;
        const bool first = !memory.started;
        const st::Result result = st::Apply(records, 6, bones, body, shoe, ground ? level : nullptr, first ? 0.0f : float(gap), memory);
        refused += result.refused ? 1 : 0;
        for (int s = 0; s < 2; ++s)
        {
            if (!first && gap > 0.002)
            {
                const float change = (memory.turn[s] - before[s]) / float(60.0 * gap);
                opening = std::max(opening, change);
                closing.push_back(std::max(-change, 0.0f));
            }
            before[s] = memory.turn[s];
        }
        std::fprintf(out, "%.4f %.4f\n", double(memory.turn[0]), double(memory.turn[1]));
        last = v[0], ++rows;
    }
    std::fclose(in), std::fclose(out);
    std::sort(closing.begin(), closing.end());
    std::printf("%zu rows, %zu views, %zu refused, opening at most %.2f, closing p99 %.2f, at most %.2f deg per 1/60 s\n", rows, views, refused, double(opening),
                closing.empty() ? 0.0 : double(closing[closing.size() * 99 / 100]), closing.empty() ? 0.0 : double(closing.back()));
    return refused ? 1 : 0;
}
