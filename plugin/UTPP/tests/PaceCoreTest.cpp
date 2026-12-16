// Walk by default: PaceCore (key hold / double press) and the sprint rules of scripts/utpp_default_pace.reds against a model of the game's
// sprint latch (SprintDecisions.EnterCondition / ToStand, CrouchDecisions.ToSprint, the input lock of SprintEvents.OnEnter).
#include "../src/input/PaceCore.hpp"

#include <cstdio>
#include <string>
#include <vector>

#ifndef UTPP_PACE_MUTATION
#define UTPP_PACE_MUTATION 0
#endif

using namespace utpp::pace;

namespace
{
int g_fails = 0;

void Check(bool aOk, const std::string& aWhat)
{
    if (aOk)
        return;
    ++g_fails;
    std::printf("FAIL %s\n", aWhat.c_str());
}

constexpr int64_t kMs = 1000000;

struct Span // the key is held in [from, to) ms
{
    int from, to;
};

bool HeldAt(const std::vector<Span>& aKey, double aMs)
{
    for (const Span& s : aKey)
        if (aMs >= s.from && aMs < s.to)
            return true;
    return false;
}

// pace per frame from 0 to aEndMs
std::vector<std::pair<double, int>> Run(PaceCore& aCore, const std::vector<Span>& aKey, int aEndMs, double aFps)
{
    std::vector<std::pair<double, int>> out;
    for (int f = 0;; ++f)
    {
        const double ms = f * 1000.0 / aFps;
        if (ms >= aEndMs)
            return out;
        out.emplace_back(ms, aCore.Step(HeldAt(aKey, ms), static_cast<int64_t>(ms * 1e6)));
    }
}

int PaceAt(const std::vector<std::pair<double, int>>& aRun, double aMs)
{
    int p = 0;
    for (const auto& [ms, pace] : aRun)
        if (ms <= aMs)
            p = pace;
    return p;
}

// ---- the game's locomotion around the sprint, reduced to what the latch needs: V keeps running forward
enum State
{
    kStand,
    kCrouch,
    kCrouchSprint,
    kSprint,
    kJump
};

struct Game
{
    State state = kStand;
    bool toggled = false;  // SprintToggled
    bool lock = false;     // sprintInputLock
    bool option = true;    // the option applies (false: first person, gamepad, ...)
    bool blocked = false;  // the game refuses the sprint (aiming, no stamina)
    bool perk = false;     // crouch sprint perk
    bool reloading = false; // a reload the sprint would cancel
    int cancelled = 0;
    int64_t stateNs = 0; // state entry
    bool heldIntoCrouch = false; // the key is still held since V last stood or ran
    bool wasHeld = false;
    PaceCore core;

    int Pace(bool aHeld, int64_t aNow)
    {
        return option ? static_cast<int>(core.Step(aHeld, aNow)) : 0;
    }

    bool EnterCondition(bool aHeld, int64_t aNow)
    {
        const int pace = Pace(aHeld, aNow);
        if (pace == kPaceWalk || pace == kPaceRun)
        {
            toggled = false;
            if (aHeld)
                return false;
        }
        // vanilla
        if (!aHeld && !toggled)
            return false;
        if (blocked)
        {
            toggled = false;
            return false;
        }
        if (aHeld && !lock)
            toggled = true;
        return toggled && !lock;
    }

    bool ToStand(bool aHeld, int64_t aNow)
    {
        if (blocked) // vanilla: no release rule for the toggle key
            return true;
        const int pace = Pace(aHeld, aNow);
#if UTPP_PACE_MUTATION == 1
        if (pace != 0 && !aHeld)
#else
        if (pace == kPaceWalk || pace == kPaceRun)
#endif
        {
            toggled = false;
            return true;
        }
        return false;
    }

    bool RefusesCrouchSprint(bool aHeld, int64_t aNow)
    {
        const int pace = Pace(aHeld, aNow);
        return pace != 0 && (!aHeld || (pace != kPaceSprint && heldIntoCrouch));
    }

    void EnterSprint(bool aHeld)
    {
        state = kSprint;
        if (aHeld)
            lock = true;
        if (reloading)
        {
            reloading = false;
            ++cancelled;
        }
    }

    void Frame(bool aHeld, int64_t aNow)
    {
        const bool released = wasHeld && !aHeld;
        wasHeld = aHeld;
        switch (state)
        {
        case kStand:
            if (EnterCondition(aHeld, aNow))
                EnterSprint(aHeld);
            break;
        case kCrouch: // CrouchDecisions.ToSprint: one press or its release starts a sprint
            if (perk)
            {
#if UTPP_PACE_MUTATION == 3
                if (option && !aHeld)
#else
                if (RefusesCrouchSprint(aHeld, aNow)) // ToCrouchSprint wrap
#endif
                {
                    Pace(aHeld, aNow);
                    toggled = false;
                    break;
                }
                toggled |= released;
                if (aHeld || toggled)
                    state = kCrouchSprint;
                break;
            }
            if (option) // ToSprint wrap: only a press made in this crouch
            {
                Pace(aHeld, aNow);
                if (!aHeld || core.HeldSeconds() >= static_cast<float>(static_cast<double>(aNow - stateNs) * 1e-9))
                {
                    toggled = false;
                    break;
                }
            }
            toggled |= released;
            if (aHeld || toggled)
                EnterSprint(aHeld);
            break;
        case kCrouchSprint: // the game ends it on a new press only
            if (RefusesCrouchSprint(aHeld, aNow))
                state = kCrouch;
            break;
        case kSprint:
            if (ToStand(aHeld, aNow))
                state = kStand;
            break;
        case kJump:
            break;
        }
        // the locomotion update: vanilla frees the lock with the key, the option frees it for the held second press
        if (!aHeld)
            lock = false;
        const int pace = Pace(aHeld, aNow);
        heldIntoCrouch = aHeld && (heldIntoCrouch || state == kStand || state == kSprint);
#if UTPP_PACE_MUTATION != 2
        if (pace == kPaceSprint && state != kSprint && !reloading)
            lock = false;
#else
        (void)pace;
#endif
    }
};

// frames spent sprinting in [aFrom, aTo) ms
int SprintFrames(Game& aGame, const std::vector<Span>& aKey, int aFrom, int aTo, double aFps, int& aTotal)
{
    int n = 0;
    aTotal = 0;
    for (int f = static_cast<int>(aFrom * aFps / 1000.0); f * 1000.0 / aFps < aTo; ++f)
    {
        const double ms = f * 1000.0 / aFps;
        aGame.Frame(HeldAt(aKey, ms), static_cast<int64_t>(ms * 1e6));
        n += aGame.state == kSprint;
        ++aTotal;
    }
    return n;
}
} // namespace

int main()
{
    for (const double fps : {30.0, 60.0, 144.0})
    {
        const std::string at = " at " + std::to_string(static_cast<int>(fps)) + " fps";
        const double frame = 1000.0 / fps;
        {
            PaceCore c;
            const auto r = Run(c, {{500, 2000}}, 3000, fps);
            Check(PaceAt(r, 400) == kPaceWalk, "nothing held = walk" + at);
            Check(PaceAt(r, 500 + frame + 1) == kPaceRun, "a press runs on the next frame" + at);
            Check(PaceAt(r, 1990) == kPaceRun, "one long hold stays a run" + at);
            Check(PaceAt(r, 2200) == kPaceRun, "the run is kept right after the release" + at);
            Check(PaceAt(r, 2260 + frame) == kPaceWalk, "walk again after the gap" + at);
            Check(c.Presses() == 1 && c.DoublePresses() == 0, "one press counted" + at);
        }
        {
            PaceCore c;
            const auto r = Run(c, {{500, 600}, {700, 1500}}, 2500, fps);
            bool walked = false;
            for (const auto& [ms, pace] : r)
                walked |= ms > 500 + frame && ms < 1500 && pace == kPaceWalk;
            Check(!walked, "no walk inside a double press" + at);
            Check(PaceAt(r, 700 + frame + 1) == kPaceSprint && PaceAt(r, 1490) == kPaceSprint, "the held second press sprints" + at);
            Check(PaceAt(r, 1500 + frame + 1) == kPaceRun && PaceAt(r, 1800) == kPaceWalk, "release: run, then walk" + at);
            Check(c.DoublePresses() == 1, "one double press counted" + at);
        }
        {
            PaceCore c;
            const auto r = Run(c, {{500, 600}, {950, 1500}}, 2000, fps);
            Check(PaceAt(r, 1400) == kPaceRun, "a slow second press only runs" + at);
        }
        {
            PaceCore c;
            c.FlipBase();
            auto r = Run(c, {{500, 600}}, 2000, fps);
            Check(PaceAt(r, 100) == kPaceRun && PaceAt(r, 1500) == kPaceRun, "flipped base: run without the key" + at);
            c.FlipBase();
            Check(c.Step(false, 3000 * kMs) == kPaceWalk, "flipped back: walk" + at);
        }
        int total = 0;
        {
            Game g;
            Check(SprintFrames(g, {{100, 1500}}, 0, 2500, fps, total) == 0, "stand, one press held: never a sprint" + at);
        }
        {
            Game g;
            g.state = kCrouch;
            const int n = SprintFrames(g, {{100, 1500}}, 0, 2500, fps, total);
            Check(n <= 1 && g.state == kStand, "crouch, one press held: at most one sprint frame, got " + std::to_string(n) + at);
        }
        {
            Game g;
            const std::vector<Span> key{{100, 200}, {300, 1500}};
            SprintFrames(g, key, 0, 400, fps, total);
            const int n = SprintFrames(g, key, 400, 1400, fps, total);
            Check(n == total, "double press held: sprint for the whole hold" + at);
            SprintFrames(g, key, 1400, 1600, fps, total);
            Check(g.state == kStand, "release ends the sprint" + at);
            Check(SprintFrames(g, key, 1600, 2500, fps, total) == 0, "no sprint after the release" + at);
        }
        {
            Game g; // jump out of a sprint with the key held, land standing
            const std::vector<Span> key{{100, 200}, {300, 3000}};
            SprintFrames(g, key, 0, 1000, fps, total);
            g.state = kJump;
            g.toggled = false;
            SprintFrames(g, key, 1000, 1600, fps, total);
            g.state = kStand;
            SprintFrames(g, key, 1600, 1700, fps, total);
            Check(g.state == kSprint, "jump out of a held sprint: the sprint resumes on landing" + at);
        }
        {
            Game g; // aiming stops the sprint, it resumes with the key still held
            const std::vector<Span> key{{100, 200}, {300, 3000}};
            SprintFrames(g, key, 0, 1000, fps, total);
            g.blocked = true;
            SprintFrames(g, key, 1000, 1100, fps, total);
            Check(g.state == kStand, "aim ends the sprint" + at);
            g.blocked = false;
            SprintFrames(g, key, 1100, 1300, fps, total);
            Check(g.state == kSprint, "the held sprint resumes after the aim" + at);
        }
        {
            Game g; // run with the key held, then crouch: V stays crouched, a new press stands up into a run
            const std::vector<Span> key{{100, 1000}, {1600, 2500}};
            SprintFrames(g, key, 0, 500, fps, total);
            g.state = kCrouch;
            g.stateNs = 500 * kMs;
            SprintFrames(g, key, 500, 1500, fps, total);
            Check(g.state == kCrouch, "crouch out of a held run: V stays crouched" + at);
            SprintFrames(g, key, 1500, 2000, fps, total);
            Check(g.state == kStand, "a new press in the crouch stands up" + at);
        }
        {
            Game g; // crouch sprint perk: held = crouch sprint, released = crouch
            g.perk = true;
            g.state = kCrouch;
            const std::vector<Span> key{{100, 1000}};
            SprintFrames(g, key, 0, 900, fps, total);
            Check(g.state == kCrouchSprint, "perk: the held key is the crouch sprint" + at);
            SprintFrames(g, key, 900, 1200, fps, total);
            Check(g.state == kCrouch, "perk: the release ends the crouch sprint" + at);
        }
        {
            Game g; // perk, crouch during a held run: V stays crouched, a new press is the crouch sprint
            g.perk = true;
            const std::vector<Span> key{{100, 1500}, {2000, 2900}};
            SprintFrames(g, key, 0, 700, fps, total);
            g.state = kCrouch;
            g.stateNs = 700 * kMs;
            SprintFrames(g, key, 700, 1400, fps, total);
            Check(g.state == kCrouch, "perk, crouch out of a held run: V stays crouched" + at);
            SprintFrames(g, key, 1400, 1900, fps, total);
            Check(g.state == kCrouch, "perk, the key released in the crouch: V stays crouched" + at);
            SprintFrames(g, key, 1900, 2800, fps, total);
            Check(g.state == kCrouchSprint, "perk, a new press in the crouch: crouch sprint" + at);
            g.state = kCrouch; // the game ends it (V stopped); the same hold, pressed in the crouch, goes on
            SprintFrames(g, key, 2800, 2890, fps, total);
            Check(g.state == kCrouchSprint, "perk, a hold that began in the crouch starts the crouch sprint again" + at);
        }
        {
            Game g; // perk: a dodge, vault or fall out of the crouch sprint; the same hold goes on after it
            g.perk = true;
            g.state = kCrouch;
            const std::vector<Span> key{{300, 3000}};
            SprintFrames(g, key, 0, 1000, fps, total);
            Check(g.state == kCrouchSprint, "perk: crouch sprint before the dodge" + at);
            g.state = kJump;
            SprintFrames(g, key, 1000, 1400, fps, total);
            g.state = kCrouch;
            g.stateNs = 1400 * kMs;
            SprintFrames(g, key, 1400, 2000, fps, total);
            Check(g.state == kCrouchSprint, "perk: the crouch sprint goes on after a crouched dodge" + at);
        }
        {
            Game g; // perk, a held run, first person for a moment in the crouch: back in third person the crouch sprint ends
            g.perk = true;
            const std::vector<Span> key{{100, 3000}};
            SprintFrames(g, key, 0, 700, fps, total);
            g.state = kCrouch;
            g.stateNs = 700 * kMs;
            SprintFrames(g, key, 700, 1000, fps, total);
            g.option = false;
            SprintFrames(g, key, 1000, 1500, fps, total);
            Check(g.state == kCrouchSprint, "option not applied: the game's crouch sprint" + at);
            g.option = true;
            SprintFrames(g, key, 1500, 2000, fps, total);
            Check(g.state == kCrouch, "option applied again: the hold since the run ends it" + at);
        }
        {
            Game g; // perk, the held sprint ends in a crouch (after the slide): it goes on as the crouch sprint
            g.perk = true;
            const std::vector<Span> key{{100, 200}, {300, 2000}};
            SprintFrames(g, key, 0, 1000, fps, total);
            Check(g.state == kSprint, "perk: the held second press sprints" + at);
            g.state = kCrouch;
            g.stateNs = 1000 * kMs;
            SprintFrames(g, key, 1000, 1500, fps, total);
            Check(g.state == kCrouchSprint, "perk: a held sprint goes on as the crouch sprint" + at);
        }
        {
            Game g; // a reload interrupts the held sprint: not cancelled, the sprint resumes after it
            const std::vector<Span> key{{100, 200}, {300, 3000}};
            SprintFrames(g, key, 0, 1000, fps, total);
            g.state = kStand;
            g.reloading = true;
            SprintFrames(g, key, 1000, 1800, fps, total);
            Check(g.state == kStand && g.cancelled == 0, "a reload is not cancelled by the held sprint" + at);
            g.reloading = false;
            SprintFrames(g, key, 1800, 1900, fps, total);
            Check(g.state == kSprint, "the held sprint resumes after the reload" + at);
        }
        {
            Game g; // first person: the game's own latch; back in third person the latched sprint ends
            g.option = false;
            const std::vector<Span> key{{100, 200}};
            SprintFrames(g, key, 0, 1000, fps, total);
            Check(g.state == kSprint, "option not applied: the game's toggle sprint" + at);
            g.option = true;
            SprintFrames(g, key, 1000, 1200, fps, total);
            Check(g.state == kStand, "option applied again: the latched sprint ends" + at);
        }
    }
    // several samples in one frame change nothing
    {
        PaceCore c;
        for (int i = 0; i < 3; ++i)
            c.Step(true, 100 * kMs);
        for (int i = 0; i < 3; ++i)
            c.Step(false, 200 * kMs);
        Check(c.Step(true, 300 * kMs) == kPaceSprint && c.Step(true, 300 * kMs) == kPaceSprint && c.DoublePresses() == 1,
              "repeated samples count one press");
    }
    std::printf("%s: %d failure(s)\n", g_fails ? "FAILED" : "PASS default pace", g_fails);
    return g_fails ? 1 : 0;
}
