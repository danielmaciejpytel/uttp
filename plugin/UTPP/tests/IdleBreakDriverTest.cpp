// Idle breaks through the real host + motion driver (mm/IdleBreaks.hpp, mm/IdleBreakFeed.hpp, MotionDriver StepLocked).
//
//   utpp_mm_idlebreak_driver_test <driver-data> <basedb> [<woman .utppmm with the break clips>]
//
// 1. Loader: the Female database with entry-less clips appended (stand-in break clips: copies of the idle loops under the break names,
//    plus a looping copy as the relaxed stand loop) loads; the new clips have db mask 0, no database, no selectable row; every old
//    clip / row / feature / search result is unchanged.
// 2. Off (driver default): the appended database plays bit-identically to the original one (idle + start), so appending clips moves
//    no pick.
// 3. Neutral table, 30 / 60 / 144 Hz: a break starts after > 3 s on the idle loop as a new timeline with a 0.5 s QuadraticInOut blend
//    on the break clip (looked up by name); while it plays the matcher is held on the idle loop and the evaluator continues the break
//    without a jump; at <= 0.75 s left it hands back to the matcher's idle loop over 0.75 s QuadraticInOut; every feed publishes a finite
//    pose without a pop; the same seed gives the same breaks and poses.
// 4. Interruption: a stick press during a break hands back to the matcher on the same feed (new timeline, the matcher's clip).
// 5. Relaxed table: the relaxed loop is shown from the first idle feed (0.75 s QuadraticInOut), relaxed stand breaks play over it and
//    restart it at 0, and moving hands back to the matcher; the feet have no contact while the loop blends in (stance change) and are
//    planted again after it. The Neutral table keeps the contacts on every idle feed.
// 6. Fists drawn (the Game overlay): the Unarmed weapon mode blocks breaks and the relaxed loop, Always plays the breaks.
// With the third argument the same checks run on the real database with the break clips (the bake of the break clips).
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include <filesystem>
#include <functional>
#include <limits>
#include <map>

#include "../src/mm/IdleBreakFeed.hpp"
#include "MotionDbAppendClip.hpp"

namespace
{
namespace ib = mm::idlebreak;

bool ReadAll(const std::string& aPath, std::vector<uint8_t>& aOut)
{
    std::ifstream f(aPath, std::ios::binary);
    if (!f)
        return false;
    aOut.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return !aOut.empty();
}

int32_t ClipIndex(const mm::motion::MotionDatabase& aDb, std::string_view aName) { return ib::FindClip(aDb, aName); }

// ---- 1. loader
bool BuildStandInDb(const std::string& aSrc, const std::string& aOut, std::unique_ptr<mm::motion::MotionDatabase>& aDb)
{
    std::vector<uint8_t> bytes;
    Check(ReadAll(aSrc, bytes), "read the Female database");
    mm::motion::MotionDatabase orig;
    std::string err;
    mm::motion::MotionHeader h;
    std::memcpy(&h, bytes.data(), sizeof h);
    Check(orig.LoadFromMemory(bytes, h.rigHash, err), "original database loads: " + err);
    const int32_t stand = ClipIndex(orig, ib::kIdleLoopClip[0]), crouch = ClipIndex(orig, ib::kIdleLoopClip[1]);
    Check(stand >= 0 && crouch >= 0, "idle loops in the database");
    if (stand < 0 || crouch < 0)
        return false;
    std::vector<utpp::test::AppendSpec> specs;
    for (const ib::Row& r : ib::kRows)
        specs.push_back({static_cast<uint32_t>(r.stance == ib::Stance::Stand ? stand : crouch), std::string(r.clip), r.stance == ib::Stance::Stand ? 150u : 120u, false});
    for (const ib::Row& r : ib::kRelaxedRows)
        if (r.stance == ib::Stance::Stand)
            specs.push_back({static_cast<uint32_t>(stand), std::string(r.clip), 165u, false});
    specs.push_back({static_cast<uint32_t>(stand), std::string(ib::kTables[1].idleLoop[0]), 0u, true});
    std::vector<uint8_t> app = bytes;
    Check(utpp::test::AppendClips(app, specs, err), "append the stand-in clips: " + err);
    aDb = std::make_unique<mm::motion::MotionDatabase>();
    const bool ok = aDb->LoadFromMemory(app, h.rigHash, err);
    Check(ok, "database with entry-less clips loads: " + err);
    if (!ok)
        return false;
    Check(aDb->NumClips() == orig.NumClips() + specs.size(), "clip count + " + std::to_string(specs.size()));
    Check(aDb->NumRows() == orig.NumRows() && aDb->NumDatabases() == orig.NumDatabases() && aDb->NumFrames() > orig.NumFrames(),
          "rows / databases unchanged, frames appended");
    int bad = 0;
    for (uint32_t c = 0; c < orig.NumClips(); ++c)
        bad += std::memcmp(&orig.Clip(c), &aDb->Clip(c), sizeof(mm::motion::MotionClipRecord)) != 0 || orig.ClipName(c) != aDb->ClipName(c);
    Check(bad == 0, "old clip records unchanged (" + std::to_string(bad) + ")");
    int entryless = 0, inDb = 0;
    for (uint32_t c = orig.NumClips(); c < aDb->NumClips(); ++c)
    {
        entryless += aDb->Clip(c).dbMask == 0 && aDb->Clip(c).numSelectable == 0;
        for (uint32_t d = 0; d < aDb->NumDatabases(); ++d)
            inDb += aDb->ClipInDatabase(c, d);
    }
    Check(entryless == static_cast<int>(specs.size()) && inDb == 0, "new clips: db mask 0, no database");
    int rowDiff = 0, searchDiff = 0;
    for (uint32_t d = 0; d < orig.NumDatabases(); ++d)
    {
        const auto& D = orig.Db(d);
        rowDiff += std::memcmp(orig.Features(d, 0), aDb->Features(d, 0), sizeof(float) * D.dims * D.numRows) != 0;
        if (!D.numRows)
            continue;
        std::vector<uint8_t> none(D.numRows, 0);
        const uint32_t probe = D.numRows / 2;
        const auto a = orig.SearchLinear(d, orig.Features(d, probe), none.data(), std::numeric_limits<float>::max());
        const auto b = aDb->SearchLinear(d, aDb->Features(d, probe), none.data(), std::numeric_limits<float>::max());
        searchDiff += a.localRow != b.localRow || a.cost != b.cost;
    }
    Check(rowDiff == 0 && searchDiff == 0, "features and search results unchanged");
    const int32_t loop = ClipIndex(*aDb, ib::kTables[1].idleLoop[0]);
    Check(loop >= 0 && ib::ClipDataFromDb(*aDb, loop).looping, "relaxed loop stand-in is a loop");
    std::filesystem::create_directories(std::filesystem::path(aOut).parent_path());
    std::ofstream o(aOut, std::ios::binary);
    o.write(reinterpret_cast<const char*>(app.data()), static_cast<std::streamsize>(app.size()));
    return o.good();
}

// ---- driver runs
struct Tick
{
    bool stepped = false, published = false;
    uint64_t hash = 0;
    float step = 0.0f; // max per-bone angle to the previous published pose (deg)
    float contact[2] = {-1.0f, -1.0f}; // foot contacts handed to the leg tail with this feed
    motiondriver::IdleBreakProbe p;
};

struct Script
{
    float idleS = 20.0f;      // stand still this long
    float moveS = 0.0f;       // then push the stick forward this long
    bool crouch = false;
    float moveAtBreakS = -1;  // >= 0: push the stick this long after the first break started (instead of idleS)
    float cameraYawDeg = 0.0f; // camera yaw against V (UTPP convention: + = left)
    // called before every feed (feed index, time, the feed input; settings may change here) and after it (the tick)
    std::function<void(int, float, motionhost::FeedInput&)> before;
    std::function<void(int, float, const Tick&)> after;
};

std::vector<Tick> Run(const Rig& aRig, float aHz, const Script& aS)
{
    std::vector<Tick> out;
    if (!ResetBase(aRig))
        return out;
    motionhost::SetOffsetRoot(true);
    motionhost::SetHoldPose(true);
    motiondriver::SetEnabled(true);
    const float dt = 1.0f / aHz;
    motionhost::FeedInput f;
    f.tppActive = true;
    f.haveAir = true;
    f.onGround = true;
    f.distToGround = 0;
    float vy = 0.0f, tBreak = -1.0f, t = 0.0f;
    mm::integ::PoseSnapshot prev{};
    bool havePrev = false;
    const int total = static_cast<int>(aHz * (aS.idleS + aS.moveS));
    for (int i = 0; i < total; ++i, t += dt)
    {
        bool moving = t >= aS.idleS;
        if (aS.moveAtBreakS >= 0.0f)
            moving = tBreak >= 0.0f && t >= tBreak + aS.moveAtBreakS;
        vy = moving ? std::fmin(3.0f, vy + 8.0f * dt) : 0.0f;
        f.dt = dt;
        f.velWorld[0] = 0;
        f.velWorld[1] = vy;
        f.move[0] = 0;
        f.move[1] = moving ? 1.0f : 0.0f;
        f.cameraYawDeg = aS.cameraYawDeg;
        f.haveTarget = moving;
        f.targetYawDeg = 0;
        f.locoState = aS.crouch ? mm::integ::kLocoCrouch : mm::integ::kLocoStand;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        f.yawAheadDeg = std::numeric_limits<float>::quiet_NaN();
        f.playerYawDeg = 0;
        if (aS.before)
            aS.before(i, t, f);
        motiondriver::FeedAirFromInput(f);
        g_log = {};
        motionhost::Feed(f);
        Tick k;
        k.stepped = g_log.stepCalled && g_log.stepResult;
        k.contact[0] = g_log.tailContact[0];
        k.contact[1] = g_log.tailContact[1];
        k.p = motiondriver::TestIdleBreakProbe();
        if (k.p.event == static_cast<int32_t>(ib::Event::StartBreak) && tBreak < 0.0f)
            tBreak = t;
        if (ReadPublished())
        {
            k.published = true;
            k.hash = SnapHash(g_read);
            if (havePrev)
                k.step = MaxAngleDeg(prev, g_read);
            prev = g_read;
            havePrev = true;
        }
        if (aS.after)
            aS.after(i, t, k);
        out.push_back(k);
    }
    return out;
}

void Setup(const std::string& aData, const std::string& aDb, const Rig& aRig, int aBody = 0)
{
    motiondriver::SetEnabled(false);
    motiondriver::Paths paths = DataPaths(aData, aBody ? "man" : "woman");
    paths.files.db = aDb;
    motiondriver::SetPathsOverride(aBody, paths);
    motiondriver::SetRigBody(aBody);
    ResetBase(aRig);
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, 1.f / 60);
    motiondriver::WaitLoader();
}

bool Ev(const Tick& k, ib::Event e) { return k.p.event == static_cast<int32_t>(e); }

// The fastest motion of a clip: the largest per-bone rotation between two of its frames, in degrees per 1/60 s.
float ClipMaxStepDeg(const mm::motion::MotionDatabase& aDb, int32_t aClip)
{
    if (aClip < 0)
        return 0.0f;
    const auto& c = aDb.Clip(static_cast<uint32_t>(aClip));
    const uint32_t nb = aDb.Header().numBones;
    float best = 0.0f;
    for (uint32_t f = 0; f + 1 < c.numFrames; ++f)
    {
        const auto* a = aDb.Pose(c.firstFrame + f);
        const auto* b = aDb.Pose(c.firstFrame + f + 1);
        for (uint32_t j = 0; j < nb; ++j)
        {
            const float d = std::fabs(a[j].qx * b[j].qx + a[j].qy * b[j].qy + a[j].qz * b[j].qz + a[j].qw * b[j].qw);
            best = std::fmax(best, 2.0f * std::acos(std::fmin(d, 1.0f)) * 57.29578f);
        }
    }
    return best * aDb.Header().fps / 60.0f;
}

float ClipSpeedCached(const mm::motion::MotionDatabase& aDb, int32_t aClip)
{
    static std::map<std::pair<const void*, int32_t>, float> cache;
    const auto key = std::make_pair(static_cast<const void*>(&aDb), aClip);
    const auto it = cache.find(key);
    if (it != cache.end())
        return it->second;
    return cache[key] = ClipMaxStepDeg(aDb, aClip);
}

// The pop check (degrees per 1/60 s): a feed may turn a bone as fast as the fastest clip on screen in that feed (the clips the evaluator
// played in the last 0.8 s, which covers the 0.75 s blends, and the matcher's pick) plus a quarter and one degree, at least 6 degrees.
// A pop (a pose jump between clips) exceeds the clips' own motion. Only the feeds with aScope set are checked. Returns the worst
// step - limit (< 0 = no pop) with the step, limit and fastest clip of that feed.
float WorstPop(const mm::motion::MotionDatabase& aDb, const std::vector<Tick>& aR, float aHz, const std::vector<bool>& aScope, float& aStep,
               float& aLimit, float& aFastest)
{
    float worst = -1e9f;
    aStep = aLimit = aFastest = 0.0f;
    const int window = static_cast<int>(std::ceil(0.8f * aHz));
    for (size_t i = 1; i < aR.size(); ++i)
    {
        if (!aScope[i] || !aR[i].published)
            continue;
        float fastest = ClipSpeedCached(aDb, aR[i].p.matcherClip);
        for (int j = static_cast<int>(i); j >= 0 && j >= static_cast<int>(i) - window; --j)
            fastest = std::fmax(fastest, ClipSpeedCached(aDb, aR[j].p.evalClip));
        const float limit = std::fmax(6.0f, 1.25f * fastest + 1.0f);
        const float step60 = aR[i].step * aHz / 60.0f; // per 1/60 s: a slower feed rate turns the bones further per feed
        if (step60 - limit > worst)
        {
            worst = step60 - limit;
            aStep = step60;
            aLimit = limit;
            aFastest = fastest;
        }
    }
    return worst;
}

void CheckNeutral(const mm::motion::MotionDatabase& aDb, const std::vector<Tick>& aR, float aHz, const std::string& aTag)
{
    const int32_t loop = ClipIndex(aDb, ib::kIdleLoopClip[0]);
    int steps = 0, starts = 0, ends = 0, startOk = 0, endOk = 0, playOk = 0, playTicks = 0, holdTicks = 0, firstStart = -1, firstLoop = -1;
    float maxStep = 0.0f, maxStepIdle = 0.0f;
    bool inBreak = false;
    int32_t breakClip = -1;
    std::vector<bool> scope(aR.size(), false); // the feeds of a break and of its blend-out
    int tailLeft = 0;
    for (size_t i = 0; i < aR.size(); ++i)
    {
        const Tick& k = aR[i];
        steps += k.stepped;
        scope[i] = inBreak || tailLeft > 0 || Ev(k, ib::Event::StartBreak);
        tailLeft = std::max(0, tailLeft - 1);
        if (Ev(k, ib::Event::EndBreak) || Ev(k, ib::Event::Interrupt))
            tailLeft = static_cast<int>(std::ceil(0.8f * aHz));
        if (firstLoop < 0 && k.p.matcherClip == loop)
            firstLoop = static_cast<int>(i);
        if (Ev(k, ib::Event::StartBreak))
        {
            ++starts;
            if (firstStart < 0)
                firstStart = static_cast<int>(i);
            const int32_t want = k.p.row >= 0 ? ClipIndex(aDb, ib::kRows[k.p.row].clip) : -2;
            startOk += k.p.evalClip == want && k.p.evalJumped && k.p.evalBlendValid && k.p.evalQuadratic &&
                       std::fabs(k.p.evalBlendTime - 0.5f) < 1e-6f && k.p.matcherClip == loop;
            inBreak = true;
            breakClip = k.p.evalClip;
            continue;
        }
        if (Ev(k, ib::Event::EndBreak))
        {
            ++ends;
            endOk += k.p.evalClip == loop && k.p.matcherClip == loop && k.p.evalJumped && k.p.evalQuadratic &&
                     std::fabs(k.p.evalBlendTime - 0.75f) < 1e-6f;
            inBreak = false;
            continue;
        }
        if (inBreak)
        {
            ++playTicks;
            playOk += k.p.evalClip == breakClip && !k.p.evalJumped && k.p.matcherClip == loop;
            holdTicks += k.p.hold;
            maxStep = std::fmax(maxStep, k.step);
        }
        else if (i > 0)
            maxStepIdle = std::fmax(maxStepIdle, k.step);
    }
    const float tLoop = firstLoop / aHz, tStart = firstStart / aHz;
    float popStep = 0.0f, popLimit = 0.0f, fastest = 0.0f;
    const float worstPop = WorstPop(aDb, aR, aHz, scope, popStep, popLimit, fastest);
    char d[400];
    std::snprintf(d, sizeof d, "loop from %.2f s, first break %.2f s, %d starts (%d ok), %d ends (%d ok), %d/%d break feeds ok, hold %d, max step "
                  "break %.2f / idle %.2f deg per feed (worst feed vs its clips: %.2f per 1/60 s, fastest clip on screen %.2f, limit %.2f), "
                  "%d/%zu feeds stepped",
                  double(tLoop), double(tStart), starts, startOk, ends, endOk, playOk, playTicks, holdTicks, double(maxStep), double(maxStepIdle),
                  double(popStep), double(fastest), double(popLimit), steps, aR.size());
    std::printf("INFO %s %s\n", aTag.c_str(), d);
    Check(steps == static_cast<int>(aR.size()), aTag + ": every feed steps v2", d);
    Check(firstLoop >= 0 && firstStart > firstLoop && tStart - tLoop > 3.0f - 1e-3f && tStart - tLoop < 3.0f + 3.0f / aHz + 1e-3f,
          aTag + ": first break 3 s after the idle loop", d);
    Check(starts >= 2 && startOk == starts, aTag + ": break start = new timeline, the break clip, 0.5 s QuadraticInOut", d);
    Check(ends >= 1 && endOk == ends, aTag + ": break end = the matcher's idle loop over 0.75 s QuadraticInOut", d);
    Check(playTicks > 0 && playOk == playTicks && holdTicks >= playTicks - 2, aTag + ": the break plays on, the matcher held on the loop", d);
    Check(worstPop < 0.0f, aTag + ": no pop while a break plays or blends", d);
}
// 7.-9.: switching off during a hand-back, the holster weapon mode, the aim yaw side of the rows. (A turn in place during a break is
// covered by the controller test only: the driver turns V on the spot while aiming, right after an aim / shot with a ranged weapon
// drawn, or on the feed she stops moving; each of these already keeps a break from playing - busy, or not on the idle loop.)
void CheckMore(const mm::motion::MotionDatabase& aDb, const std::string& aName, const Rig& aRig)
{
    (void)aDb;
    // 7. switched off during a Relaxed hand-back (fists drawn: the relaxed loop hands back on the spot and releases the feet for its blend):
    //    the release and Disable_AO end with the option, the feet carry the same contacts as a run with the option off all along
    {
        int ctrlWithout = -1, loopEnd = 0;
        for (int table : {0, 2})
        {
            motiondriver::SetIdleBreaks(table);
            motiondriver::SetIdleBreaksWeapon(1);
            motiondriver::SetIdleBreakSeed(3);
            motiondriver::SetOverlayInputs(0, 0, false, false);
            Script s;
            s.idleS = 5.0f;
            int drawAt = -1;
            s.before = [&](int i, float t, motionhost::FeedInput&) {
                if (drawAt < 0 && t >= 2.0f)
                {
                    motiondriver::SetOverlayInputs(5, 1, false, false);
                    drawAt = i;
                }
                else if (drawAt >= 0 && i == drawAt + 1)
                    motiondriver::SetIdleBreaks(0);
            };
            const auto r = Run(aRig, 60.0f, s);
            int without = 0, released = 0, n = 0;
            float ao = 0.0f;
            for (size_t i = 180; i < r.size(); ++i) // from 1 s after the switch
            {
                if (!r[i].published)
                    continue;
                ++n;
                without += r[i].contact[0] < 0.5f && r[i].contact[1] < 0.5f;
                released += r[i].p.noContact;
                ao = std::fmax(ao, std::fabs(r[i].p.disableAo));
            }
            if (table == 0)
            {
                ctrlWithout = without;
                continue;
            }
            loopEnd = drawAt >= 0 && Ev(r[drawAt], ib::Event::LoopEnd);
            char d[200];
            std::snprintf(d, sizeof d, "loop end at the draw %d, %d of %d feeds without contacts (off all along: %d), %d feeds released, Disable_AO %.3f",
                          loopEnd, without, n, ctrlWithout, released, double(ao));
            std::printf("INFO %s off during a hand-back: %s\n", aName.c_str(), d);
            Check(loopEnd && n > 0 && without == ctrlWithout && released == 0 && ao == 0.0f,
                  aName + " switched off during a hand-back: contacts and Disable_AO back to normal", d);
        }
        motiondriver::SetOverlayInputs(0, 0, false, false);
        motiondriver::SetIdleBreaks(0);
    }
    // 8. holster weapon mode (fists drawn): a request 3 s after V stands still, again every 3 s; after the script holstered (0.3 s
    //    later) the breaks play 3 s on; drawn again = a new stretch with one new request; an unanswered request is not repeated
    {
        motiondriver::SetIdleBreaks(1);
        motiondriver::SetIdleBreaksWeapon(2);
        motiondriver::SetIdleBreakSeed(11);
        motiondriver::SetOverlayInputs(5, 1, false, false);
        Script s;
        s.idleS = 16.0f;
        std::vector<float> takes;
        float holsterAt = -1.0f, holstered = -1.0f, firstBreak = -1.0f;
        int breaksAfterDraw = 0;
        s.before = [&](int, float t, motionhost::FeedInput&) {
            if (holsterAt >= 0.0f && t >= holsterAt)
            {
                motiondriver::SetOverlayInputs(0, 0, false, false); // the game's unequip finished
                holstered = t;
                holsterAt = -2.0f;
            }
            if (t >= 9.0f && t < 9.0f + 0.5f / 60.0f + 1e-4f)
                motiondriver::SetOverlayInputs(5, 1, false, false); // drawn again: a new idle stretch
        };
        s.after = [&](int, float t, const Tick& k) {
            if (motiondriver::TakeIdleBreakHolster())
            {
                takes.push_back(t);
                if (takes.size() == 1)
                    holsterAt = t + 0.3f; // the later requests stay unanswered (the game refused)
            }
            if (Ev(k, ib::Event::StartBreak))
            {
                if (firstBreak < 0.0f)
                    firstBreak = t;
                breaksAfterDraw += t > 9.05f;
            }
        };
        Run(aRig, 60.0f, s);
        char d[220];
        std::snprintf(d, sizeof d, "%zu requests taken (%.2f s, %.2f s), holstered at %.2f s, first break %.2f s, %d breaks after the second draw",
                      takes.size(), takes.size() > 0 ? double(takes[0]) : -1.0, takes.size() > 1 ? double(takes[1]) : -1.0, double(holstered),
                      double(firstBreak), breaksAfterDraw);
        std::printf("INFO %s holster mode: %s\n", aName.c_str(), d);
        Check(takes.size() == 3 && takes[0] > 3.0f && takes[0] < 4.0f && takes[1] > 12.0f && takes[1] < 12.5f &&
                  takes[2] > takes[1] + 3.0f - 1e-3f && takes[2] < takes[1] + 3.2f,
              aName + " holster mode: a request 3 s after V stands still with a weapon, again 3 s after an unanswered one", d);
        Check(holstered > 0.0f && firstBreak > holstered + 3.0f && firstBreak < holstered + 3.2f && breaksAfterDraw == 0,
              aName + " holster mode: after the holster the breaks play 3 s on, none with the weapon drawn again", d);

        // a request taken late (0.67 s) or after V moved is void; moving all along never asks
        bool late = true, moved = true;
        int reqAt = -1;
        motiondriver::SetIdleBreakSeed(11);
        Script s2;
        s2.idleS = 6.0f;
        s2.after = [&](int i, float, const Tick& k) {
            if (reqAt < 0 && k.p.holsterRequests >= 1)
                reqAt = i;
            if (reqAt >= 0 && i == reqAt + 40)
                late = motiondriver::TakeIdleBreakHolster();
        };
        Run(aRig, 60.0f, s2);
        const int lateReq = reqAt;
        reqAt = -1;
        motiondriver::SetIdleBreakSeed(11);
        Script s3;
        s3.idleS = 6.0f;
        s3.before = [&](int i, float, motionhost::FeedInput& f) {
            if (reqAt >= 0 && i > reqAt)
            {
                f.move[1] = 1.0f;
                f.velWorld[1] = 1.0f;
                f.haveTarget = true;
            }
        };
        s3.after = [&](int i, float, const Tick& k) {
            if (reqAt < 0 && k.p.holsterRequests >= 1)
                reqAt = i;
            if (reqAt >= 0 && i == reqAt + 3)
                moved = motiondriver::TakeIdleBreakHolster();
        };
        Run(aRig, 60.0f, s3);
        motiondriver::SetIdleBreakSeed(11);
        Script s4;
        s4.idleS = 0.0f;
        s4.moveS = 6.0f;
        Run(aRig, 60.0f, s4);
        const uint32_t movingReqs = motiondriver::TestIdleBreakProbe().holsterRequests;
        std::snprintf(d, sizeof d, "late take %d (request feed %d), take after moving %d (request feed %d), requests while moving %u", late,
                      lateReq, moved, reqAt, movingReqs);
        std::printf("INFO %s holster mode: %s\n", aName.c_str(), d);
        Check(lateReq >= 0 && !late && reqAt >= 0 && !moved && movingReqs == 0,
              aName + " holster mode: a late or overtaken request is void, moving never asks", d);
        motiondriver::SetOverlayInputs(0, 0, false, false);
        motiondriver::SetIdleBreaks(0);
        motiondriver::SetIdleBreaksWeapon(1);
    }
    // 8b. a hip shot (rifle drawn, breaks with every weapon) while a break plays: the break hands back on that feed, none starts during the
    //     shot and the raised pose after it, and the wait for the next one counts from the end of that pose
    {
        motiondriver::SetIdleBreaks(1);
        motiondriver::SetIdleBreaksWeapon(0);
        motiondriver::SetIdleBreakSeed(5);
        motiondriver::SetOverlayInputs(1, 1, false, false);
        int breakAt = -1, shotAt = -1, handAt = -1, next = -1;
        Script s;
        s.idleS = 16.0f;
        s.before = [&](int i, float, motionhost::FeedInput& f) {
            f.psmBlock = mm::integ::kPsmWeaponKnown | mm::integ::kPsmWeaponDrawn;
            if (breakAt >= 0 && i == breakAt + 30)
            {
                motiondriver::SetWeaponAction(8);
                shotAt = i;
            }
            if (shotAt >= 0 && i == shotAt + 10)
                motiondriver::SetWeaponAction(0);
        };
        s.after = [&](int i, float, const Tick& k) {
            if (Ev(k, ib::Event::StartBreak) && breakAt < 0)
                breakAt = i;
            else if (Ev(k, ib::Event::StartBreak) && shotAt >= 0 && next < 0)
                next = i;
            if (shotAt >= 0 && handAt < 0 && Ev(k, ib::Event::Interrupt))
                handAt = i;
        };
        Run(aRig, 60.0f, s);
        char d[200];
        std::snprintf(d, sizeof d, "break at feed %d, shot at %d, hand-back at %d, next break at %d", breakAt, shotAt, handAt, next);
        std::printf("INFO %s hip shot during a break: %s\n", aName.c_str(), d);
        // the raised pose stays at least 0.75 s after the shot, a break needs 3 s of quiet idle
        Check(shotAt > 0 && handAt >= shotAt && handAt <= shotAt + 1 && next > shotAt + static_cast<int>((0.75f + 3.0f) * 60.0f),
              aName + " a hip shot hands the break back and holds the next one off until the raised pose is over", d);
        motiondriver::SetWeaponAction(0);
        motiondriver::SetOverlayInputs(0, 0, false, false);
        motiondriver::SetIdleBreaks(0);
        motiondriver::SetIdleBreaksWeapon(1);
    }
    // 9. aim yaw side (Relaxed stand rows v01 [-180, 10] and v08 [-10, 180]; the camera stands in for the aim target): the camera 90 deg to
    //    V's left (aim yaw -90 in the + = right convention) never picks v08, 90 deg to her right never picks v01
    {
        motiondriver::SetIdleBreaks(2);
        motiondriver::SetIdleBreaksWeapon(1);
        int wrong = 0, starts = 0, right = 0;
        float yawLeft = 0.0f, yawRight = 0.0f;
        for (float cam : {90.0f, -90.0f})
            for (uint64_t seed : {21ull, 22ull})
            {
                motiondriver::SetIdleBreakSeed(seed);
                Script s;
                s.idleS = 90.0f;
                s.cameraYawDeg = cam;
                for (const Tick& k : Run(aRig, 60.0f, s))
                {
                    if (!Ev(k, ib::Event::StartBreak) || k.p.row < 0)
                        continue;
                    ++starts;
                    const std::string_view clip = ib::kRelaxedRows[k.p.row].clip;
                    const bool v01 = clip == "M_Relaxed_Stand_Idle_Break_v01", v08 = clip == "M_Relaxed_Stand_Idle_Break_v08";
                    wrong += cam > 0.0f ? v08 : v01;
                    right += cam > 0.0f ? v01 : v08;
                    (cam > 0.0f ? yawLeft : yawRight) = k.p.aoYawDeg;
                }
            }
        motiondriver::SetIdleBreaks(0);
        char d[200];
        std::snprintf(d, sizeof d, "%d breaks, %d on the wrong side, %d of the side-only row; aim yaw camera left %.1f, right %.1f", starts, wrong,
                      right, double(yawLeft), double(yawRight));
        std::printf("INFO %s aim yaw side: %s\n", aName.c_str(), d);
        Check(starts >= 20 && wrong == 0 && std::fabs(yawLeft + 90.0f) < 1.0f && std::fabs(yawRight - 90.0f) < 1.0f,
              aName + " aim yaw side: rows outside their aim yaw range are never picked (camera +-90 deg)", d);
    }
}
} // namespace

int main(int argc, char** argv)
{
    DriverOptionBaseline();
    if (argc < 3)
    {
        std::puts("usage utpp_mm_idlebreak_driver_test <driver-data> <basedb> [<woman db with break clips> [<man db with break clips>]]");
        return 2;
    }
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    const std::string data = argv[1];
    const std::string origDb = DataPaths(data, "woman").files.db;
    const std::string standIn = (std::filesystem::current_path() / "idlebreak_driver_db" / "utpp_motion_woman.utppmm").string();
    std::unique_ptr<mm::motion::MotionDatabase> standDb;
    if (!BuildStandInDb(origDb, standIn, standDb))
    {
        std::printf("FAILED: stand-in database\n");
        return 1;
    }
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Rig rig;
    Check(RigFromDb(origDb, rig), "rig from the motion database");

    // 2. off: the appended database plays bit-identically
    {
        Script s;
        s.idleS = 8.0f;
        s.moveS = 2.0f;
        motiondriver::SetIdleBreaks(0);
        Setup(data, origDb, rig);
        const auto a = Run(rig, 60.0f, s);
        Setup(data, standIn, rig);
        const auto b = Run(rig, 60.0f, s);
        int diff = 0, pub = 0;
        for (size_t i = 0; i < a.size() && i < b.size(); ++i)
        {
            diff += a[i].hash != b[i].hash || a[i].published != b[i].published;
            pub += a[i].published;
        }
        Check(a.size() == b.size() && diff == 0 && pub > 0, "off: the database with break clips plays bit-identically (" +
                                                                std::to_string(diff) + " of " + std::to_string(a.size()) + " differ)");
    }

    struct DbCase
    {
        std::string name, path;
        int body;
    };
    std::vector<DbCase> dbs = {{"stand-in", standIn, 0}};
    if (argc >= 4 && argv[3][0])
        dbs.push_back({"break bake", argv[3], 0});
    if (argc >= 5 && argv[4][0])
        dbs.push_back({"break bake male", argv[4], 1});
    for (const auto& [name, path, body] : dbs)
    {
        Rig manRig;
        if (body == 1)
            Check(RigFromDb(path, manRig), name + ": rig from the male database");
        const Rig& brig = body == 1 ? manRig : rig;
        std::vector<uint8_t> bytes;
        std::unique_ptr<mm::motion::MotionDatabase> db = std::make_unique<mm::motion::MotionDatabase>();
        std::string err;
        mm::motion::MotionHeader h{};
        if (!ReadAll(path, bytes) || (std::memcpy(&h, bytes.data(), sizeof h), !db->LoadFromMemory(bytes, h.rigHash, err)))
        {
            Check(false, name + ": load " + path + " " + err);
            continue;
        }
        Setup(data, path, brig, body);
        // 3. Neutral
        motiondriver::SetIdleBreaks(1);
        motiondriver::SetIdleBreaksWeapon(1);
        for (float hz : {60.0f, 30.0f, 144.0f})
        {
            motiondriver::SetIdleBreakSeed(4242);
            Script s;
            s.idleS = 20.0f;
            const auto r = Run(brig, hz, s);
            const auto p = motiondriver::TestIdleBreakProbe();
            char tag[96];
            std::snprintf(tag, sizeof tag, "%s neutral %.0f Hz", name.c_str(), double(hz));
            Check(p.rows == ib::kRowCount && p.loops == 0 && p.seed == 4242, std::string(tag) + ": 10 rows found by name, seed 4242");
            CheckNeutral(*db, r, hz, tag);
            if (hz == 60.0f)
            {
                // the Neutral table keeps the idle stance: no feed of the idle stretch loses its foot contacts
                int noContact = 0, withContact = 0;
                for (const Tick& k : r)
                    if (k.published && k.p.matcherClip == ClipIndex(*db, ib::kIdleLoopClip[0]))
                    {
                        noContact += k.contact[0] < 0.5f && k.contact[1] < 0.5f;
                        withContact += k.contact[0] >= 0.5f || k.contact[1] >= 0.5f;
                    }
                Check(noContact == 0 && withContact > 0, std::string(tag) + ": foot contacts kept through the breaks (" +
                                                             std::to_string(noContact) + " idle feeds without)");
                motiondriver::SetIdleBreakSeed(4242);
                const auto again = Run(brig, hz, s);
                int diff = 0;
                for (size_t i = 0; i < r.size() && i < again.size(); ++i)
                    diff += r[i].hash != again[i].hash || r[i].p.row != again[i].p.row;
                Check(again.size() == r.size() && diff == 0, std::string(tag) + ": same seed -> same breaks and poses");
            }
        }
        // 4. interruption by the stick
        for (float hz : {60.0f, 30.0f})
        {
            motiondriver::SetIdleBreakSeed(99);
            Script s;
            s.idleS = 12.0f;
            s.moveAtBreakS = 1.0f;
            const auto r = Run(brig, hz, s);
            int pressAt = -1, handAt = -1;
            float tBreak = -1.0f;
            for (size_t i = 0; i < r.size(); ++i)
            {
                const float t = i / hz;
                if (tBreak < 0.0f && Ev(r[i], ib::Event::StartBreak))
                    tBreak = t;
                if (pressAt < 0 && tBreak >= 0.0f && t >= tBreak + 1.0f)
                    pressAt = static_cast<int>(i);
                if (pressAt >= 0 && handAt < 0 && !r[i].p.forced)
                    handAt = static_cast<int>(i);
            }
            const bool ok = pressAt >= 0 && handAt >= 0 && handAt - pressAt <= 1 && r[handAt].p.evalJumped &&
                            r[handAt].p.evalClip == r[handAt].p.matcherClip && Ev(r[handAt], ib::Event::Interrupt);
            char d[160];
            std::snprintf(d, sizeof d, "stick at feed %d, hand-back at feed %d (event %d, eval clip %d, matcher %d)", pressAt, handAt,
                          handAt >= 0 ? r[handAt].p.event : -1, handAt >= 0 ? r[handAt].p.evalClip : -1, handAt >= 0 ? r[handAt].p.matcherClip : -1);
            std::printf("INFO %s interrupt %.0f Hz: %s\n", name.c_str(), double(hz), d);
            Check(ok, name + " interrupt " + std::to_string(int(hz)) + " Hz: the stick hands back to the matcher within one feed", d);
        }
        // crouch: crouch rows only
        {
            motiondriver::SetIdleBreakSeed(5);
            Script s;
            s.idleS = 15.0f;
            s.crouch = true;
            const auto r = Run(brig, 60.0f, s);
            int starts = 0, wrong = 0;
            for (const Tick& k : r)
                if (Ev(k, ib::Event::StartBreak))
                {
                    ++starts;
                    wrong += k.p.row < 0 || ib::kRows[k.p.row].stance != ib::Stance::Crouch;
                }
            Check(starts >= 1 && wrong == 0, name + " crouch: crouch breaks only (" + std::to_string(starts) + ")");
        }
        // 5. Relaxed
        {
            motiondriver::SetIdleBreaks(2);
            motiondriver::SetIdleBreakSeed(17);
            Script s;
            s.idleS = 20.0f;
            s.moveS = 1.5f;
            const auto r = Run(brig, 60.0f, s);
            const auto p = motiondriver::TestIdleBreakProbe();
            const int32_t relaxedLoop = ClipIndex(*db, ib::kTables[1].idleLoop[0]);
            int loopStart = -1, starts = 0, wrongRow = 0, endsToLoop = 0, ends = 0, steps = 0, handBack = -1, moveAt = static_cast<int>(60.0f * s.idleS);
            float maxStep = 0.0f;
            std::vector<bool> scope(r.size(), false);
            for (size_t i = 0; i < r.size(); ++i)
            {
                const Tick& k = r[i];
                steps += k.stepped;
                scope[i] = static_cast<int>(i) < moveAt;
                if (loopStart < 0 && Ev(k, ib::Event::LoopStart))
                    loopStart = k.p.evalClip == relaxedLoop && k.p.evalJumped && k.p.evalQuadratic && std::fabs(k.p.evalBlendTime - 0.75f) < 1e-6f
                                    ? static_cast<int>(i) : -2;
                if (Ev(k, ib::Event::StartBreak))
                {
                    ++starts;
                    wrongRow += k.p.row < 0 || ib::kRelaxedRows[k.p.row].clip.find("Relaxed") == std::string_view::npos;
                }
                if (Ev(k, ib::Event::EndBreak))
                {
                    ++ends;
                    endsToLoop += k.p.evalClip == relaxedLoop && k.p.evalJumped && k.p.evalQuadratic;
                }
                if (static_cast<int>(i) >= moveAt && handBack < 0 && !k.p.forced)
                    handBack = static_cast<int>(i);
                if (static_cast<int>(i) < moveAt)
                    maxStep = std::fmax(maxStep, k.step);
            }
            float popStep = 0.0f, popLimit = 0.0f, fastest = 0.0f;
            const float worstPop = WorstPop(*db, r, 60.0f, scope, popStep, popLimit, fastest);
            char d[360];
            std::snprintf(d, sizeof d, "rows %d loops %d, loop start feed %d, %d breaks (%d wrong rows), %d ends (%d to the relaxed loop), "
                          "hand-back feed %d (move at %d), max step %.2f deg per 1/60 s (worst feed vs its clips: %.2f, fastest clip on "
                          "screen %.2f, limit %.2f), %d/%zu stepped",
                          p.rows, p.loops, loopStart, starts, wrongRow, ends, endsToLoop, handBack, moveAt, double(maxStep), double(popStep),
                          double(fastest), double(popLimit), steps, r.size());
            std::printf("INFO %s relaxed: %s\n", name.c_str(), d);
            Check(p.rows == ib::kRelaxedRowCount && p.loops == 1, name + " relaxed: 13 rows and the relaxed loop found by name", d);
            Check(loopStart >= 0 && loopStart < 60, name + " relaxed: the relaxed loop starts in the first second (0.75 s QuadraticInOut)", d);
            Check(starts >= 2 && wrongRow == 0 && ends >= 1 && endsToLoop == ends, name + " relaxed: relaxed breaks, each ending in the relaxed loop", d);
            Check(handBack >= moveAt && handBack <= moveAt + 1, name + " relaxed: moving hands back to the matcher within one feed", d);
            Check(steps == static_cast<int>(r.size()) && worstPop < 0.0f, name + " relaxed: every feed steps, no pop", d);
            // stance blend into the relaxed loop: no foot contacts while it blends (0.75 s), contacts again once it stands
            if (loopStart >= 0)
            {
                int blendWith = 0, standWithout = 0, standN = 0;
                for (int i = loopStart; i < static_cast<int>(r.size()) && i < moveAt; ++i)
                {
                    const float t = static_cast<float>(i - loopStart) / 60.0f;
                    if (r[i].p.event == static_cast<int32_t>(ib::Event::StartBreak))
                        break;
                    if (t < 0.7f)
                        blendWith += r[i].contact[0] >= 0.5f || r[i].contact[1] >= 0.5f;
                    else if (t > 1.0f)
                    {
                        ++standN;
                        standWithout += r[i].contact[0] < 0.5f || r[i].contact[1] < 0.5f;
                    }
                }
                char c[160];
                std::snprintf(c, sizeof c, "%d blend feeds with a contact, %d of %d standing feeds without", blendWith, standWithout, standN);
                Check(blendWith == 0 && standN > 0 && standWithout == 0, name + " relaxed: feet released for the stance blend, planted after it", c);
            }
            motiondriver::SetIdleBreaks(0);
        }
        // 6. weapon mode with fists / a melee weapon drawn (the Game overlay): Unarmed blocks breaks and the relaxed loop, Always plays
        {
            motiondriver::SetOverlayInputs(5, 1, false, false);
            int startsUnarmed = 0, loopsUnarmed = 0, startsAlways = 0;
            for (int mode : {1, 0})
            {
                for (int table : {1, 2})
                {
                    motiondriver::SetIdleBreaks(table);
                    motiondriver::SetIdleBreaksWeapon(mode);
                    motiondriver::SetIdleBreakSeed(7);
                    Script s;
                    s.idleS = 10.0f;
                    for (const Tick& k : Run(brig, 60.0f, s))
                    {
                        const bool start = Ev(k, ib::Event::StartBreak), loop = Ev(k, ib::Event::LoopStart);
                        (mode == 1 ? startsUnarmed : startsAlways) += start;
                        loopsUnarmed += mode == 1 && loop;
                    }
                }
            }
            motiondriver::SetOverlayInputs(0, 0, false, false);
            motiondriver::SetIdleBreaks(0);
            motiondriver::SetIdleBreaksWeapon(1);
            char d[120];
            std::snprintf(d, sizeof d, "unarmed: %d breaks, %d loop starts; always: %d breaks", startsUnarmed, loopsUnarmed, startsAlways);
            Check(startsUnarmed == 0 && loopsUnarmed == 0 && startsAlways >= 2, name + " fists drawn: blocked in Unarmed, played in Always", d);
        }
        CheckMore(*db, name, brig);
    }
    motiondriver::SetIdleBreaks(0);
    motiondriver::SetEnabled(false);
    motiondriver::Shutdown();
    std::printf("%s: %d passed, %d failed\n", g_fail ? "FAILED" : "PASSED", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
