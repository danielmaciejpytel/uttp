// Body scale of the third-person player (src/mm/BodyScale.hpp): the Root record gets the factor only between Begin and End, a record that
// is not the unit transform is refused, and the factor moves at a limited rate at every frame rate.
#include "../src/mm/BodyScale.hpp"

#include <cstdio>
#include <cstring>
#include <limits>

using namespace utpp::mm::bodyscale;

static int g_fail = 0;
static void Check(bool aOk, const char* aWhat)
{
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat);
    g_fail += aOk ? 0 : 1;
}

int main()
{
    const float unit[kRecordFloats] = {0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0};
    float root[kRecordFloats];
    std::memcpy(root, unit, sizeof(root));
    {
        RootWrite w;
        Check(w.Begin(root, 1.05f) && root[8] == 1.05f && root[9] == 1.05f && root[10] == 1.05f, "Begin writes one uniform factor");
        Check(std::memcmp(root, unit, 8 * sizeof(float)) == 0 && root[11] == unit[11], "position, rotation and padding stay");
        w.End();
        Check(std::memcmp(root, unit, sizeof(root)) == 0, "End restores the record bit for bit");
        root[8] = 1.5f;
        w.End();
        Check(root[8] == 1.5f, "a second End writes nothing");
        std::memcpy(root, unit, sizeof(root));
        Check(!w.Begin(root, 1.0f) && std::memcmp(root, unit, sizeof(root)) == 0, "factor 1 writes nothing");
        Check(!w.Begin(nullptr, 1.05f), "no record: refused");
        root[8] = 1.05f;
        Check(!w.Begin(root, 1.05f), "a record that already carries a scale is refused");
        std::memcpy(root, unit, sizeof(root));
        root[1] = 0.2f;
        Check(!w.Begin(root, 1.05f), "a Root away from the origin is refused");
        root[1] = std::numeric_limits<float>::quiet_NaN();
        Check(!w.Begin(root, 1.05f), "a broken record is refused");
    }
    Check(Clamp(2.0f) == kMax && Clamp(0.1f) == kMin && Clamp(std::numeric_limits<float>::quiet_NaN()) == 1.0f, "the factor is bounded");
    const int64_t hz = 10'000'000;
    for (const int fps : {30, 60, 144})
    {
        Fade f;
        int64_t now = 1000;
        float step = 0.0f, prev = f.Step(true, 1.10f, now, hz);
        const bool startsAtGameSize = prev == 1.0f;
        for (int i = 0; i < fps; ++i)
        {
            now += hz / fps;
            const float v = f.Step(true, 1.10f, now, hz);
            step = std::fmax(step, v - prev);
            prev = v;
        }
        Check(startsAtGameSize && prev == 1.10f && step <= kRatePerSecond / static_cast<float>(fps) + 1e-4f,
              "the factor reaches the target within a second at a limited rate");
        Check(f.Step(false, 1.10f, now + 1, hz) == 1.0f, "without permission the size is the game's at once");
        Check(f.Step(true, 1.10f, now + 10 * hz, hz) == 1.0f, "a new permission starts from the game's size");
    }
    std::printf("body scale: %d failures\n", g_fail);
    return g_fail ? 1 : 0;
}
