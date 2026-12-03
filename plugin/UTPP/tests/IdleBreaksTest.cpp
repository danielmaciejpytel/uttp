// Offline test of the idle-break player (src/mm/IdleBreaks.hpp).
//
//   utpp_mm_idlebreaks_test --rules <choosers_rules.txt> --clips <retarget out dir>... [--relaxed-clips <dir>]... [--db <.utppmm>]...
//
// 1. Rule fidelity: the Neutral rows equal the IdleBreak rows of the state machine table in the chooser rules (clip, Get_AO_Yaw
//    range, StartTime, BlendTime, UseMM=False, weight; Stand_Idle_Break_v05 has none); the Relaxed rows equal the 'Idle Breaks'
//    table of the default character (clip, AO.X range, StartTime, BlendTime, QuadraticInOut, weight) and its 'Idle Loops' rows.
// 2. Clip presence by name: the 11 Neutral break clips in every --clips dir (durations, Disable_AO set = Stand v03/v04/v05 +
//    Crouch v01/v04/v05); the 8 Relaxed stand breaks and the Relaxed stand loop in every --relaxed-clips dir; names searched in
//    every --db (informational).
// 3. Selection: stand / crouch sets of both tables, inclusive yaw bounds, the two AO rules, uniform distribution, deterministic
//    sequence per seed.
// 4. Controller at 30 / 60 / 144 fps on the real clip data: break after > 3 s idle, StartTime / blend 0.5, end at <= 0.75 s
//    remaining with blend 0.75, timer restart, no break while moving / busy / air / turn / transition / weapon (Unarmed),
//    breaks with a weapon in Always mode, interruption on the same update, stance change, Disable_AO weight, NoValidAnim,
//    QuadraticInOut weights, the Relaxed loop override (start at 0, restart after a break, hand-back when blocked) and the
//    Holster request.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "../src/mm/IdleBreaks.hpp"
#include "../src/mm/MiniJson.hpp"

using namespace utpp::mm::idlebreak;

static int g_pass = 0;
static int g_fail = 0;

static void Check(bool aOk, const std::string& aWhat)
{
    if (aOk)
        ++g_pass;
    else
    {
        ++g_fail;
        std::printf("FAIL: %s\n", aWhat.c_str());
    }
}

static bool ReadFile(const std::string& aPath, std::string& aOut)
{
    std::ifstream f(aPath, std::ios::binary);
    if (!f)
        return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    aOut = ss.str();
    return true;
}

static float ParseAfter(const std::string& aLine, const std::string& aKey, bool& aFound)
{
    const size_t p = aLine.find(aKey);
    aFound = p != std::string::npos;
    return aFound ? std::stof(aLine.substr(p + aKey.size())) : 0.0f;
}

static std::string ClipOf(const std::string& aLine)
{
    const size_t arrow = aLine.find("=> ");
    return arrow == std::string::npos ? "" : aLine.substr(arrow + 3, aLine.find(' ', arrow + 3) - arrow - 3);
}

// "<lo> <= <var> <= <hi>" on a rule line
static bool RangeOf(const std::string& aLine, const std::string& aVar, float& aLo, float& aHi)
{
    const std::string mid = " <= " + aVar + " <= ";
    const size_t ao = aLine.find(mid);
    if (ao == std::string::npos)
        return false;
    const size_t amp = aLine.rfind("&& ", ao);
    aLo = std::stof(aLine.substr(amp + 3, ao - amp - 3));
    aHi = std::stof(aLine.substr(ao + mid.size()));
    return true;
}

// ---- 1. rule fidelity
static void CheckRowLine(const std::string& aLine, const Row& r, const std::string& aVar, const std::string& aTag)
{
    const std::string clip = ClipOf(aLine);
    Check(clip == r.clip, aTag + " clip " + clip + " == " + std::string(r.clip));
    float lo = 0.0f, hi = 0.0f;
    const bool has = RangeOf(aLine, aVar, lo, hi);
    Check(has == r.hasAoRange, aTag + " AO range presence");
    if (has)
        Check(lo == r.aoYawMin && hi == r.aoYawMax, aTag + " AO range values");
    bool f1 = false, f2 = false, f3 = false;
    const float st = ParseAfter(aLine, "StartTime=", f1);
    const float bt = ParseAfter(aLine, "BlendTime=", f2);
    const float w = ParseAfter(aLine, "weight=", f3);
    Check(f1 && std::fabs(st - r.startTime) < 1e-6f, aTag + " StartTime");
    Check(f2 && std::fabs(bt - r.blendTime) < 1e-6f, aTag + " BlendTime");
    Check(f3 && std::fabs(w - r.weight) < 1e-6f, aTag + " weight");
    Check((aLine.find("Stand") != std::string::npos) == (r.stance == Stance::Stand), aTag + " stance");
}

static void TestRules(const std::string& aPath)
{
    std::string text;
    Check(ReadFile(aPath, text), "read rules " + aPath);
    std::istringstream in(text);
    std::string line;
    int n = 0, nr = 0, loops = 0;
    bool v05Row = false;
    bool inMover = false, inBreaks = false, inLoops = false;
    while (std::getline(in, line))
    {
        if (line.rfind("CHOOSER ", 0) == 0)
        {
            inMover = line.find("CHT_MoverCharacterAnimations_PoseMatch") != std::string::npos;
            inBreaks = inLoops = false;
        }
        if (inMover && line.find("TABLE Idle Breaks") != std::string::npos)
            inBreaks = true, inLoops = false;
        else if (inMover && line.find("TABLE Idle Loops") != std::string::npos)
            inLoops = true, inBreaks = false;
        else if (inMover && line.find("TABLE ") != std::string::npos)
            inBreaks = inLoops = false;
        // Relaxed (default character) table
        if (inBreaks && line.find("Idle_Break") != std::string::npos && line.find("=> ") != std::string::npos)
        {
            if (nr < kRelaxedRowCount)
            {
                CheckRowLine(line, kRelaxedRows[nr], "AO.X", "relaxed row " + std::to_string(nr));
                Check(line.find("BlendCurve=QuadraticInOut") != std::string::npos, "relaxed row QuadraticInOut");
            }
            ++nr;
            continue;
        }
        if (inLoops && line.find("_Idle_Loop") != std::string::npos && line.find("=> ") != std::string::npos)
        {
            const int s = line.find("Stance == Crouch") != std::string::npos ? 1 : 0;
            Check(ClipOf(line) == kTables[1].idleLoop[s], "relaxed idle loop " + std::to_string(s));
            bool f = false;
            Check(std::fabs(ParseAfter(line, "BlendTime=", f) - kIdleLoopBlendTime) < 1e-6f && f, "relaxed idle loop blend 0.75");
            Check(std::fabs(ParseAfter(line, "StartTime=", f)) < 1e-6f && f, "relaxed idle loop StartTime 0");
            Check(line.find("BlendCurve=QuadraticInOut") != std::string::npos, "relaxed idle loop QuadraticInOut");
            ++loops;
            continue;
        }
        // Neutral (state machine) table
        if (line.find("StateMachineState in {IdleBreak}") == std::string::npos || line.find("Idle_Break") == std::string::npos)
            continue;
        if (line.find(kUnlistedClip) != std::string::npos)
            v05Row = true;
        if (n < kRowCount)
        {
            CheckRowLine(line, kRows[n], "Get_AO_Yaw", "rule row " + std::to_string(n));
            Check(line.find("UseMM=False") != std::string::npos, "rule row " + std::to_string(n) + " UseMM=False");
        }
        ++n;
    }
    Check(n == kRowCount, "IdleBreak rule rows " + std::to_string(n) + " == 10");
    Check(!v05Row, "Stand_Idle_Break_v05 has no chooser row");
    Check(nr == kRelaxedRowCount, "relaxed rule rows " + std::to_string(nr) + " == 13");
    Check(loops == 2, "relaxed idle loop rows " + std::to_string(loops) + " == 2");
    std::printf("rules: %d neutral + %d relaxed break rows, %d relaxed loop rows compared\n", n, nr, loops);
}

// ---- 2. clips
static std::vector<std::string> AllBreakClips()
{
    std::vector<std::string> v;
    for (const Row& r : kRows)
        v.emplace_back(r.clip);
    v.emplace_back(kUnlistedClip);
    return v;
}

static bool LoadClip(const std::string& aPath, ClipData& aOut)
{
    std::string text, err;
    if (!ReadFile(aPath, text))
        return false;
    utpp::json::Value v;
    if (!utpp::json::Parse(text, v, err))
    {
        std::printf("parse error %s: %s\n", aPath.c_str(), err.c_str());
        return false;
    }
    const auto* fps = v.Find("fps");
    const auto* nf = v.Find("num_frames");
    if (!fps || !nf || fps->num <= 0.0 || nf->num < 2.0)
        return false;
    aOut.fps = static_cast<float>(fps->num);
    aOut.duration = static_cast<float>((nf->num - 1.0) / fps->num);
    aOut.looping = aPath.find("_Idle_Loop") != std::string::npos;
    aOut.disableAO.clear();
    if (const auto* curves = v.Find("curves"))
        if (const auto* dao = curves->Find("disable_ao"); dao && dao->IsArray())
            for (const auto& s : dao->arr)
                aOut.disableAO.push_back(static_cast<float>(s.num));
    return true;
}

static std::map<std::string, ClipData> TestClips(const std::vector<std::string>& aDirs)
{
    std::map<std::string, ClipData> first;
    const char* withCurve[] = {"M_Neutral_Stand_Idle_Break_v03", "M_Neutral_Stand_Idle_Break_v04",
                               "M_Neutral_Stand_Idle_Break_v05", "M_Neutral_Crouch_Idle_Break_v01",
                               "M_Neutral_Crouch_Idle_Break_v04", "M_Neutral_Crouch_Idle_Break_v05"};
    for (size_t d = 0; d < aDirs.size(); ++d)
    {
        int found = 0, curves = 0;
        std::string missing;
        for (const std::string& name : AllBreakClips())
        {
            ClipData c;
            if (!LoadClip(aDirs[d] + "/" + name + ".utppclip.json", c))
            {
                missing += " " + name;
                continue;
            }
            ++found;
            bool expectCurve = false;
            for (const char* w : withCurve)
                expectCurve |= name == w;
            float mx = 0.0f;
            for (float s : c.disableAO)
                mx = std::max(mx, s);
            Check(expectCurve == (mx > 0.5f), aDirs[d] + " " + name + " Disable_AO presence");
            curves += mx > 0.5f ? 1 : 0;
            Check(c.duration > 0.75f + 0.6f, name + " duration > StartTime + 0.75");
            if (d == 0)
                first[name] = c;
        }
        std::printf("clips %s: %d/11 found, %d with Disable_AO, missing:%s\n", aDirs[d].c_str(), found, curves,
                    missing.empty() ? " none" : missing.c_str());
        Check(found == 11, "all 11 idle-break clips in " + aDirs[d]);
        Check(curves == 6, "6 clips with Disable_AO in " + aDirs[d]);
    }
    return first;
}

static std::map<std::string, ClipData> TestRelaxedClips(const std::vector<std::string>& aDirs)
{
    std::map<std::string, ClipData> first;
    for (size_t d = 0; d < aDirs.size(); ++d)
    {
        int found = 0;
        std::string missing;
        std::vector<std::string> names;
        for (int i = 0; i < kRelaxedRowCount; ++i)
            if (kRelaxedRows[i].stance == Stance::Stand)
                names.emplace_back(kRelaxedRows[i].clip);
        names.emplace_back(kTables[1].idleLoop[0]);
        for (const std::string& name : names)
        {
            ClipData c;
            if (!LoadClip(aDirs[d] + "/" + name + ".utppclip.json", c))
            {
                missing += " " + name;
                continue;
            }
            ++found;
            Check(c.duration > kAlmostCompleteSeconds + 1.0f, name + " duration");
            if (d == 0)
                first[name] = c;
        }
        std::printf("relaxed clips %s: %d/9 found, missing:%s\n", aDirs[d].c_str(), found, missing.empty() ? " none" : missing.c_str());
        Check(found == 9, "8 relaxed breaks + the relaxed loop in " + aDirs[d]);
    }
    return first;
}

static void ListDb(const std::string& aPath)
{
    std::string bytes;
    if (!ReadFile(aPath, bytes))
    {
        Check(false, "read db " + aPath);
        return;
    }
    std::string missing;
    int present = 0;
    for (const std::string& name : AllBreakClips())
    {
        if (bytes.find(name) != std::string::npos)
            ++present;
        else
            missing += " " + name;
    }
    Check(bytes.find(kIdleLoopClip[0]) != std::string::npos, "name search finds M_Neutral_Stand_Idle_Loop in " + aPath);
    std::printf("db %s: %d/11 neutral idle-break clips by name; missing (informational):%s\n", aPath.c_str(), present,
                missing.empty() ? " none" : missing.c_str());
}

// ---- 3. selection
static void TestSelection()
{
    auto setOf = [](const TableDef& t, Stance s, float yaw) {
        std::vector<int> v;
        for (int i = 0; i < t.count; ++i)
            if (RowPasses(t.rows[i], s, yaw))
                v.push_back(i);
        return v;
    };
    const TableDef& N = kTables[0];
    const TableDef& R = kTables[1];
    Check(setOf(N, Stance::Stand, 0.0f) == std::vector<int>{0, 1, 2, 3, 4}, "stand yaw 0: all 5 stand rows");
    Check(setOf(N, Stance::Stand, 90.0f) == std::vector<int>{0, 2, 3, 4}, "stand yaw 90: no v04");
    Check(setOf(N, Stance::Stand, -90.0f) == std::vector<int>{0, 1, 3, 4}, "stand yaw -90: no v03");
    Check(setOf(N, Stance::Stand, 10.0f) == std::vector<int>{0, 1, 2, 3, 4}, "stand yaw 10: inclusive bound");
    Check(setOf(N, Stance::Stand, 10.01f) == std::vector<int>{0, 2, 3, 4}, "stand yaw 10.01: v04 out");
    Check(setOf(N, Stance::Stand, -10.01f) == std::vector<int>{0, 1, 3, 4}, "stand yaw -10.01: v03 out");
    Check(setOf(N, Stance::Crouch, 0.0f) == std::vector<int>{5, 6, 7, 8, 9}, "crouch yaw 0: all 5 crouch rows");
    Check(setOf(N, Stance::Crouch, 90.0f) == std::vector<int>{5, 6, 7}, "crouch yaw 90: v01 v02 v03");
    Check(setOf(N, Stance::Crouch, -90.0f) == std::vector<int>{6, 7, 8, 9}, "crouch yaw -90: v02-v05");
    Check(setOf(R, Stance::Stand, 0.0f) == std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7}, "relaxed stand yaw 0: all 8");
    Check(setOf(R, Stance::Stand, -90.0f) == std::vector<int>{0, 1, 2, 3, 4, 5, 6}, "relaxed stand yaw -90 (left): v01, no v08");
    Check(setOf(R, Stance::Stand, 90.0f) == std::vector<int>{1, 2, 3, 4, 5, 6, 7}, "relaxed stand yaw 90 (right): v08, no v01");
    Check(setOf(R, Stance::Crouch, 0.0f) == std::vector<int>{8, 9, 10, 11, 12}, "relaxed crouch yaw 0: 5 crouch rows");
    Check(setOf(R, Stance::Crouch, 90.0f) == std::vector<int>{8, 9, 10}, "relaxed crouch yaw 90: v01 v02 v03");
    Check(ChooserAoYaw(false, 120.0f, 0.0f) == 0.0f, "OrientToMovement: Get_AO_Yaw = 0");
    Check(ChooserAoYaw(true, 120.0f, 0.5f) == 60.0f, "Strafe: Get_AO_Yaw lerped by Disable_AO");
    Check(TableAoYaw(N, false, 120.0f, 0.0f) == 0.0f, "Neutral table: no yaw outside Strafe");
    Check(TableAoYaw(R, false, 120.0f, 0.5f) == 120.0f, "Relaxed table: AO.X in every mode, no Disable_AO");
    Check(TableAoYaw(R, true, std::nanf(""), 0.0f) == 0.0f, "non-finite yaw -> 0");
    Check(QuadraticInOut(0.0f) == 0.0f && QuadraticInOut(1.0f) == 1.0f && QuadraticInOut(0.5f) == 0.5f &&
              std::fabs(QuadraticInOut(0.25f) - 0.125f) < 1e-6f && std::fabs(QuadraticInOut(0.75f) - 0.875f) < 1e-6f,
          "QuadraticInOut values");

    for (int tb = 0; tb < 2; ++tb)
        for (int st = 0; st < 2; ++st)
        {
            const TableDef& t = kTables[tb];
            const Stance s = static_cast<Stance>(st);
            Rng rng(12345);
            int counts[kMaxRows] = {};
            int rowsOf = 0;
            for (int i = 0; i < t.count; ++i)
                rowsOf += t.rows[i].stance == s;
            const int n = 100000;
            for (int i = 0; i < n; ++i)
                ++counts[SelectRow(t, s, 0.0f, rng)];
            int wrong = 0;
            for (int i = 0; i < t.count; ++i)
            {
                if (t.rows[i].stance != s)
                    wrong += counts[i];
                else
                    Check(std::fabs(counts[i] / double(n) - 1.0 / rowsOf) < 0.01,
                          std::string(t.rows[i].clip) + " share " + std::to_string(counts[i] / double(n)));
            }
            Check(wrong == 0, std::string(tb ? "relaxed " : "neutral ") + (st ? "crouch" : "stand") + ": no row of the other stance");
        }
    bool none[kMaxRows] = {};
    Rng r0(1);
    Check(SelectRow(Stance::Stand, 0.0f, r0, none) == -1, "no available clip -> NoValidAnim (-1)");

    auto seq = [](uint64_t seed) {
        Rng rng(seed);
        std::vector<int> v;
        for (int i = 0; i < 64; ++i)
            v.push_back(SelectRow(i % 3 ? Stance::Stand : Stance::Crouch, (i % 5 - 2) * 60.0f, rng));
        return v;
    };
    Check(seq(7) == seq(7), "same seed -> same sequence");
    Check(seq(7) != seq(8), "different seed -> different sequence");
}

// ---- 4. controller
struct Sim
{
    Controller c;
    float t = 0.0f;
    float dt;
    Sim(const std::map<std::string, ClipData>& aClips, uint64_t aSeed, float aFps, Table aTable = Table::Neutral,
        WeaponMode aWeapon = WeaponMode::Always)
        : c(aSeed, aTable, aWeapon), dt(1.0f / aFps)
    {
        for (const auto& kv : aClips)
            c.SetClip(kv.first, kv.second);
    }
    Output Step(Inputs in)
    {
        in.dt = dt;
        t += dt;
        return c.Update(in);
    }
};

static void TestController(const std::map<std::string, ClipData>& aClips)
{
    for (float fps : {30.0f, 60.0f, 144.0f})
    {
        const std::string tag = " @" + std::to_string(int(fps)) + "fps";
        const float dt = 1.0f / fps;
        // timing of the first break, its end and the restart
        {
            Sim s(aClips, 42, fps);
            Inputs in;
            float tStart = -1.0f, tEnd = -1.0f, tNext = -1.0f;
            Output startOut, endOut;
            int firstRow = -1;
            float maxDao = 0.0f, daoAtStart = -1.0f;
            int badEvents = 0;
            bool showOk = true;
            while (s.t < 30.0f && tNext < 0.0f)
            {
                const Output o = s.Step(in);
                const float tBefore = s.t - dt;
                if (o.event == Event::StartBreak && tStart < 0.0f)
                {
                    tStart = tBefore;
                    startOut = o;
                    firstRow = o.row;
                    daoAtStart = o.disableAO;
                }
                else if (o.event == Event::EndBreak && tEnd < 0.0f)
                {
                    tEnd = tBefore;
                    endOut = o;
                }
                else if (o.event == Event::StartBreak && tEnd >= 0.0f)
                    tNext = tBefore;
                if (tStart >= 0.0f && tEnd < 0.0f)
                {
                    maxDao = std::max(maxDao, o.disableAO);
                    showOk = showOk && o.showRow == firstRow && !o.showLoop;
                }
                badEvents += (o.event == Event::Interrupt || o.event == Event::NoValidAnim || o.event == Event::LoopStart) ? 1 : 0;
            }
            Check(badEvents == 0, "no Interrupt / NoValidAnim / loop override without input (Neutral)" + tag);
            Check(showOk, "the break row is shown while it plays" + tag);
            Check(tStart > 3.0f - 1e-4f && tStart <= 3.0f + 2.0f * dt, "first break after > 3 s idle: " + std::to_string(tStart) + tag);
            Check(firstRow >= 0 && kRows[firstRow].stance == Stance::Stand, "stand break row" + tag);
            if (firstRow >= 0)
            {
                const Row& r = kRows[firstRow];
                Check(startOut.clip == r.clip && startOut.startTime == r.startTime && startOut.blendTime == 0.5f && startOut.restart,
                      "StartBreak clip / StartTime / blend 0.5 / restart" + tag);
                const float dur = aClips.at(std::string(r.clip)).duration;
                const float expectEnd = tStart + (dur - 0.75f - r.startTime);
                Check(tEnd >= expectEnd - 1e-3f && tEnd <= expectEnd + 2.0f * dt + 1e-3f,
                      "EndBreak at <= 0.75 s remaining: " + std::to_string(tEnd) + " vs " + std::to_string(expectEnd) + tag);
                Check(endOut.clip == kIdleLoopClip[0] && endOut.blendTime == 0.75f && !endOut.restart && endOut.showRow < 0,
                      "EndBreak -> matcher's stand idle loop, blend 0.75 (Neutral)" + tag);
                Check(tNext > tEnd + 3.0f - 1e-3f && tNext <= tEnd + 3.0f + 2.0f * dt + 1e-3f,
                      "next break 3 s after the end: " + std::to_string(tNext - tEnd) + tag);
                const bool hasCurve = !aClips.at(std::string(r.clip)).disableAO.empty();
                Check(daoAtStart <= 0.05f, "Disable_AO starts near 0 (blend-in weight)" + tag);
                Check(hasCurve ? maxDao > 0.9f : maxDao == 0.0f, "Disable_AO max " + std::to_string(maxDao) + tag);
            }
        }
        // no break while blocked (each flag alone, 12 s); a weapon blocks in the Unarmed mode only
        const char* names[] = {"moving", "busy", "weapon (unarmed mode)", "inAir", "turnInPlace", "transition"};
        for (int f = 0; f < 6; ++f)
        {
            Sim s(aClips, 3, fps, Table::Neutral, f == 2 ? WeaponMode::Unarmed : WeaponMode::Always);
            Inputs in;
            in.moving = f == 0;
            in.busy = f == 1;
            in.weaponDrawn = f == 2;
            in.inAir = f == 3;
            in.turnInPlace = f == 4;
            in.idleLoopActive = f != 5;
            int starts = 0;
            while (s.t < 12.0f)
                starts += s.Step(in).event == Event::StartBreak ? 1 : 0;
            Check(starts == 0, std::string("no break while ") + names[f] + tag);
        }
        {
            Sim s(aClips, 3, fps, Table::Neutral, WeaponMode::Always);
            Inputs in;
            in.weaponDrawn = true;
            int starts = 0;
            while (s.t < 12.0f)
                starts += s.Step(in).event == Event::StartBreak ? 1 : 0;
            Check(starts >= 1, "a weapon does not block in the Always mode (as the reference)" + tag);
        }
        // interruption on the update that sees the blocker (latency 0), each blocker
        for (int f = 0; f < 4; ++f)
        {
            Sim s(aClips, 9, fps, Table::Neutral, WeaponMode::Unarmed);
            Inputs idle;
            while (s.c.GetPhase() != Phase::Break && s.t < 10.0f)
                s.Step(idle);
            for (int i = 0; i < int(0.5f * fps); ++i)
                s.Step(idle);
            Inputs in;
            in.moving = f == 0;
            in.busy = f == 1;
            in.weaponDrawn = f == 2;
            in.stance = f == 3 ? Stance::Crouch : Stance::Stand;
            const Output o = s.Step(in);
            Check(o.event == Event::Interrupt && o.phase == Phase::IdleLoop && o.blendTime == kDefaultInterruptBlendTime &&
                      o.showRow < 0 && !o.showLoop,
                  std::string("interrupt by ") + (f == 3 ? "stance change" : names[f]) + " on the same update" + tag);
            Check(o.breakWeight > 0.0f && o.breakWeight <= 1.0f, "break blends out after interrupt" + tag);
            Output last = o;
            for (int i = 0; i < int(fps); ++i)
                last = s.Step(in);
            Check(last.breakWeight == 0.0f && last.disableAO == 0.0f, "break weight 0 after the blend-out" + tag);
        }
        // crouch: only crouch rows, crouch idle loop on end
        for (int tb = 0; tb < 2; ++tb)
        {
            const Table table = static_cast<Table>(tb);
            const TableDef& t = Def(table);
            Sim s(aClips, 77, fps, table);
            Inputs in;
            in.stance = Stance::Crouch;
            int starts = 0, wrong = 0, ends = 0, endWrong = 0, loopShown = 0;
            while (s.t < 60.0f)
            {
                const Output o = s.Step(in);
                if (o.event == Event::StartBreak)
                {
                    ++starts;
                    wrong += t.rows[o.row].stance != Stance::Crouch;
                }
                if (o.event == Event::EndBreak)
                {
                    ++ends;
                    endWrong += o.clip != kIdleLoopClip[1];
                }
                loopShown += o.showLoop ? 1 : 0;
            }
            Check(starts >= 6 && wrong == 0 && ends >= 5 && endWrong == 0 && loopShown == 0,
                  std::string(tb ? "relaxed" : "neutral") + " crouch: " + std::to_string(starts) +
                      " breaks, only crouch rows, crouch idle loop, no loop override" + tag);
        }
    }
    // deterministic controller sequence for a seed
    auto rows = [&](uint64_t seed) {
        Sim s(aClips, seed, 60.0f);
        std::vector<int> v;
        Inputs in;
        while (s.t < 120.0f)
            if (const Output o = s.Step(in); o.event == Event::StartBreak)
                v.push_back(o.row);
        return v;
    };
    const auto a = rows(2026), b = rows(2026), c = rows(2027);
    Check(a.size() >= 10 && a == b, "controller: same seed -> same break sequence (" + std::to_string(a.size()) + ")");
    Check(a != c, "controller: different seed -> different sequence");
    // NoValidAnim without loaded clips: retried every 3 s
    {
        Controller ctl(1);
        Inputs in;
        in.dt = 1.0f / 60.0f;
        int novalid = 0, starts = 0;
        for (int i = 0; i < 60 * 10; ++i)
        {
            const Output o = ctl.Update(in);
            novalid += o.event == Event::NoValidAnim;
            starts += o.event == Event::StartBreak;
        }
        Check(novalid == 3 && starts == 0, "no clips: NoValidAnim every 3 s (" + std::to_string(novalid) + ")");
    }
    // Holster mode: one request after > 3 s idle with the weapon out, none while moving; breaks after the weapon is gone
    {
        Sim s(aClips, 5, 60.0f, Table::Neutral, WeaponMode::Holster);
        Inputs in;
        in.weaponDrawn = true;
        int req = 0, starts = 0;
        float tReq = -1.0f;
        while (s.t < 8.0f)
        {
            const Output o = s.Step(in);
            if (o.event == Event::HolsterRequest && tReq < 0.0f)
                tReq = s.t - s.dt;
            req += o.event == Event::HolsterRequest;
            starts += o.event == Event::StartBreak;
        }
        Check(req == 1 && starts == 0 && tReq > 3.0f - 1e-4f && tReq < 3.1f,
              "holster: one request after 3 s (" + std::to_string(req) + " at " + std::to_string(tReq) + ")");
        in.weaponDrawn = false;
        float tStart = -1.0f;
        const float t0 = s.t;
        while (s.t < t0 + 6.0f && tStart < 0.0f)
            if (s.Step(in).event == Event::StartBreak)
                tStart = s.t - s.dt - t0;
        Check(tStart > 3.0f - 1e-3f && tStart < 3.1f, "holster: break 3 s after the weapon is away (" + std::to_string(tStart) + ")");
        Sim m(aClips, 5, 60.0f, Table::Neutral, WeaponMode::Holster);
        Inputs mv;
        mv.weaponDrawn = true;
        mv.moving = true;
        int reqMoving = 0;
        while (m.t < 8.0f)
            reqMoving += m.Step(mv).event == Event::HolsterRequest;
        Check(reqMoving == 0, "holster: no request while moving");
    }
}

static void TestRelaxedLoop(const std::map<std::string, ClipData>& aNeutral, const std::map<std::string, ClipData>& aRelaxed)
{
    for (float fps : {30.0f, 60.0f, 144.0f})
    {
        const std::string tag = " @" + std::to_string(int(fps)) + "fps";
        Sim s(aRelaxed, 11, fps, Table::Relaxed, WeaponMode::Unarmed);
        for (const auto& kv : aNeutral)
            s.c.SetClip(kv.first, kv.second); // crouch rows
        Inputs in;
        Output o = s.Step(in);
        Check(o.event == Event::LoopStart && o.restart && o.showLoop && o.loopTime == 0.0f && o.blendTime == kIdleLoopBlendTime &&
                  o.clip == kTables[1].idleLoop[0],
              "relaxed: loop override starts at 0 over 0.75 s on the first idle update" + tag);
        float tStart = -1.0f, tEnd = -1.0f;
        Output endOut;
        bool loopContinuous = true;
        float prevLoop = 0.0f;
        int stand = 0, wrong = 0;
        while (s.t < 40.0f)
        {
            o = s.Step(in);
            if (o.event == Event::StartBreak)
            {
                if (tStart < 0.0f)
                    tStart = s.t - s.dt;
                ++stand;
                wrong += kRelaxedRows[o.row].stance != Stance::Stand || kRelaxedRows[o.row].clip.find("Relaxed") == std::string_view::npos;
            }
            if (o.event == Event::EndBreak && tEnd < 0.0f)
            {
                tEnd = s.t - s.dt;
                endOut = o;
            }
            if (tStart < 0.0f && o.showLoop)
            {
                loopContinuous = loopContinuous && o.loopTime >= prevLoop - 1e-4f;
                prevLoop = o.loopTime;
            }
        }
        Check(tStart > 3.0f && tStart < 3.0f + 2.0f / fps + 1e-3f, "relaxed: first break 3 s after the loop entry" + tag);
        Check(loopContinuous, "relaxed: loop time runs on before the first break" + tag);
        Check(stand >= 4 && wrong == 0, "relaxed: only relaxed stand rows (" + std::to_string(stand) + ")" + tag);
        Check(endOut.restart && endOut.showLoop && endOut.loopTime == 0.0f && endOut.clip == kTables[1].idleLoop[0] &&
                  endOut.blendTime == kIdleLoopBlendTime,
              "relaxed: EndBreak restarts the relaxed loop at 0 over 0.75 s" + tag);
        // hand-back when blocked: LoopEnd on the same update, nothing shown by the override
        Sim h(aRelaxed, 11, fps, Table::Relaxed, WeaponMode::Unarmed);
        Inputs idle;
        for (int i = 0; i < int(fps); ++i)
            h.Step(idle);
        Inputs mv;
        mv.moving = true;
        const Output e = h.Step(mv);
        Check(e.event == Event::LoopEnd && !e.showLoop && e.showRow < 0, "relaxed: moving ends the loop override at once" + tag);
        Inputs wp;
        wp.weaponDrawn = true;
        Sim w(aRelaxed, 11, fps, Table::Relaxed, WeaponMode::Unarmed);
        int shown = 0;
        while (w.t < 5.0f)
            shown += w.Step(wp).showLoop ? 1 : 0;
        Check(shown == 0, "relaxed: no loop override with a weapon in the Unarmed mode" + tag);
        Sim aw(aRelaxed, 11, fps, Table::Relaxed, WeaponMode::Always);
        shown = 0;
        while (aw.t < 5.0f)
            shown += aw.Step(wp).showLoop ? 1 : 0;
        Check(shown > 0, "relaxed: loop override with a weapon in the Always mode" + tag);
    }
    // the loop override is off without the loop clip
    {
        std::map<std::string, ClipData> noLoop = aRelaxed;
        noLoop.erase(std::string(kTables[1].idleLoop[0]));
        Sim s(noLoop, 11, 60.0f, Table::Relaxed);
        Inputs in;
        int shown = 0, starts = 0;
        while (s.t < 10.0f)
        {
            const Output o = s.Step(in);
            shown += o.showLoop ? 1 : 0;
            starts += o.event == Event::StartBreak;
        }
        Check(shown == 0 && starts >= 1, "relaxed without the loop clip: breaks over the matcher's loop");
    }
}

int main(int argc, char** argv)
{
    std::string rules;
    std::vector<std::string> clipDirs, relaxedDirs, dbs;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string k = argv[i];
        if (k == "--rules")
            rules = argv[i + 1];
        else if (k == "--clips")
            clipDirs.emplace_back(argv[i + 1]);
        else if (k == "--relaxed-clips")
            relaxedDirs.emplace_back(argv[i + 1]);
        else if (k == "--db")
            dbs.emplace_back(argv[i + 1]);
    }
    Check(!rules.empty(), "--rules given");
    Check(!clipDirs.empty(), "--clips given");
    Check(!relaxedDirs.empty(), "--relaxed-clips given");
    if (!rules.empty())
        TestRules(rules);
    const auto clips = TestClips(clipDirs);
    const auto relaxed = TestRelaxedClips(relaxedDirs);
    for (const auto& d : dbs)
        ListDb(d);
    TestSelection();
    if (clips.size() == 11)
        TestController(clips);
    else
        Check(false, "controller tests need the 11 clips of the first --clips dir");
    if (clips.size() == 11 && relaxed.size() == 9)
        TestRelaxedLoop(clips, relaxed);
    else
        Check(false, "relaxed tests need the 9 relaxed clips of the first --relaxed-clips dir");
    std::printf("utpp_mm_idlebreaks_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
