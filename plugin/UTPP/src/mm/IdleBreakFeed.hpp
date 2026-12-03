#pragma once
// Idle breaks on the live blend stack: the database clips of an idle-break table (looked up by name; entry-less clips appended to
// the motion database, never searched) and the per-update decision which clip the blend stack plays - the matcher's pick or a
// break / the table's own idle loop (mm/IdleBreaks.hpp Output). Every change of the shown clip is a new timeline with a blend
// request (BlendStack::Step refuses a clip change without one and the evaluator resets the stack on a jump without a blend), so
// the start of a break or of the forced loop, the end of a break and every hand-back to the matcher cross-fade.

#include <cstdint>
#include <string_view>

#include "ChooserMatcher.hpp"
#include "IdleBreaks.hpp"
#include "MotionDatabase.hpp"

namespace utpp::mm::idlebreak
{
// Database clip indices of one table: the break rows, the forced idle loop of each stance and the database idle loop of each
// stance (the matcher's clip that counts as the Idle Loop state). -1 = not in the database.
struct ClipIds
{
    int32_t row[kMaxRows];
    int32_t forcedLoop[2];
    int32_t dbLoop[2];
    int rows = 0;  // break rows found
    int loops = 0; // forced loops found
};

inline int32_t FindClip(const motion::MotionDatabase& aDb, std::string_view aName)
{
    for (uint32_t i = 0; i < aDb.NumClips(); ++i)
        if (aDb.ClipName(i) == aName)
            return static_cast<int32_t>(i);
    return -1;
}

// Clip data for the controller: duration (num_frames - 1) / fps, the loop flag and the Disable_AO samples (curve presence bit).
inline ClipData ClipDataFromDb(const motion::MotionDatabase& aDb, int32_t aClip)
{
    ClipData d;
    if (aClip < 0 || static_cast<uint32_t>(aClip) >= aDb.NumClips())
        return d;
    const motion::MotionClipRecord& c = aDb.Clip(static_cast<uint32_t>(aClip));
    d.fps = aDb.Header().fps;
    d.duration = c.numFrames > 1 ? static_cast<float>(c.numFrames - 1) / d.fps : 0.0f;
    d.looping = (c.flags & motion::kClipLoop) != 0 && c.loopPeriod != 0;
    for (uint32_t k = 0; k < aDb.NumCurves(); ++k)
    {
        const std::string_view n = aDb.CurveName(k);
        if (n != "Disable_AO" && n != "disable_ao")
            continue;
        const uint32_t bit = 1u << k;
        bool any = false;
        for (uint32_t f = 0; f < c.numFrames; ++f)
            any = any || (aDb.CurvePresence(c.firstFrame + f) & bit) != 0;
        if (!any)
            break;
        d.disableAO.resize(c.numFrames);
        for (uint32_t f = 0; f < c.numFrames; ++f)
            d.disableAO[f] = (aDb.CurvePresence(c.firstFrame + f) & bit) ? aDb.CurveValue(c.firstFrame + f, k) : 0.0f;
        break;
    }
    return d;
}

// Resolves the clips of aTable and registers the found ones with aCtl (rows whose clip is missing are never picked; a missing forced
// loop leaves the matcher's loop in place).
inline ClipIds ResolveClips(const motion::MotionDatabase& aDb, Controller& aCtl)
{
    ClipIds ids;
    const TableDef& t = aCtl.Definition();
    for (int i = 0; i < kMaxRows; ++i)
        ids.row[i] = -1;
    for (int i = 0; i < t.count; ++i)
    {
        ids.row[i] = FindClip(aDb, t.rows[i].clip);
        if (ids.row[i] >= 0)
        {
            aCtl.SetClip(t.rows[i].clip, ClipDataFromDb(aDb, ids.row[i]));
            ids.rows += aCtl.Available(i) ? 1 : 0;
        }
    }
    for (int s = 0; s < 2; ++s)
    {
        ids.dbLoop[s] = FindClip(aDb, kIdleLoopClip[s]);
        ids.forcedLoop[s] = t.forcedLoop[s] ? FindClip(aDb, t.idleLoop[s]) : -1;
        if (ids.forcedLoop[s] >= 0)
        {
            const ClipData d = ClipDataFromDb(aDb, ids.forcedLoop[s]);
            if (d.looping)
            {
                aCtl.SetClip(t.idleLoop[s], d);
                ++ids.loops;
            }
            else
                ids.forcedLoop[s] = -1; // a loop override needs a looping clip
        }
    }
    return ids;
}

// The clip the blend stack's head shows from the idle-break side (-1 = the matcher's pick).
struct FeedState
{
    int32_t shown = -1;
};

// The match result the evaluator plays this update. aMatcher = the matcher's result (unchanged for everything else), aOut = the
// controller's output of this update, aGround = V is on the ground (the fade may keep the foot height). aForced = a break or the
// forced loop is shown.
inline motion::MatchResult FeedMatch(const motion::MatchResult& aMatcher, const Output& aOut, const ClipIds& aIds, bool aGround,
                                     FeedState& aSt, bool& aForced)
{
    motion::MatchResult m = aMatcher;
    int32_t want = -1;
    float time = 0.0f;
    if (aOut.showRow >= 0 && aOut.showRow < kMaxRows && aIds.row[aOut.showRow] >= 0)
    {
        want = aIds.row[aOut.showRow];
        time = aOut.breakClipTime;
    }
    else if (aOut.showLoop)
    {
        // the forced loop of the stance whose loop is shown (only one stance has one per table)
        for (int s = 0; s < 2 && want < 0; ++s)
            want = aIds.forcedLoop[s];
        time = aOut.loopTime;
    }
    aForced = want >= 0;
    if (aForced)
    {
        const bool timeline = want != aSt.shown || aOut.restart;
        m.clip = want;
        m.clipTime = time >= 0.0f ? time : 0.0f;
        m.playRate = 1.0f;
        m.jumped = timeline;
        m.cancelledStartSupportAllowed = false;
        m.stairCadence = m.stairFlightCadence = 1.0f;
        m.stairLanded = false;
        m.blend = {};
        if (timeline)
        {
            m.blend.valid = true;
            m.blend.blendTime = aOut.blendTime > 0.0f ? aOut.blendTime : kDefaultInterruptBlendTime;
            m.blend.quadraticInOut = true;
            m.blend.fromClip = aSt.shown >= 0 ? aSt.shown : aMatcher.clip;
            m.blend.toClip = want;
            m.blend.toTime = m.clipTime;
            m.blend.groundFade = m.blend.toGround = aGround;
        }
        aSt.shown = want;
        return m;
    }
    if (aSt.shown >= 0)
    {
        // hand-back to the matcher: always a new timeline; the matcher's own blend when it jumped this update, else the end of a
        // break (the Idle Loop row's 0.75 s, QuadraticInOut) or an interruption (the motion blend time)
        m.jumped = true;
        if (!(aMatcher.jumped && aMatcher.blend.valid && aMatcher.blend.blendTime > 0.0f))
        {
            const bool end = aOut.event == Event::EndBreak;
            m.blend = {};
            m.blend.valid = true;
            m.blend.blendTime = end ? kIdleLoopBlendTime : (aOut.blendTime > 0.0f ? aOut.blendTime : kDefaultInterruptBlendTime);
            m.blend.quadraticInOut = end;
            m.blend.fromClip = aSt.shown;
            m.blend.toClip = aMatcher.clip;
            m.blend.toTime = aMatcher.clipTime;
            m.blend.groundFade = m.blend.toGround = aGround;
        }
        m.cancelledStartSupportAllowed = false;
    }
    aSt.shown = -1;
    return m;
}
} // namespace utpp::mm::idlebreak
