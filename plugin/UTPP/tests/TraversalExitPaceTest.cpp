// Running pace after climbs (mm/TraversalExitPace.hpp, setting traversal.exitKeepPace): the window opens at the hand-back from
// the traversal detail, keeps the game's acceleration while the stick is held and the capsule is below the run speed, and ends
// after 0.4 s, at 90 % of the run speed or when the stick is released.
#include <cmath>
#include <cstdio>

#include "mm/TraversalExitPace.hpp"

using namespace utpp::mm::travexit;

namespace
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const char* aName)
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aName);
}
constexpr float kDt = 1.0f / 60.0f;
constexpr float kRun = 3.85f;

// a run, a traversal of aTravFeeds feeds, then the hand-back feed
Window AfterHandBack(int aTravFeeds = 30)
{
    Window w;
    for (int i = 0; i < 30; ++i)
        w.Feed(false, kDt);
    for (int i = 0; i < aTravFeeds; ++i)
        w.Feed(true, kDt);
    w.Feed(false, kDt);
    return w;
}
} // namespace

int main()
{
    {
        Window w;
        for (int i = 0; i < 120; ++i)
            w.Feed(false, kDt);
        Check(!w.Open() && !w.Want(1.0f, 0.5f, kRun) && w.Opens() == 0, "no traversal: no window (a start from standing keeps the start profile)");
    }
    {
        Window w;
        for (int i = 0; i < 30; ++i)
            w.Feed(true, kDt);
        Check(!w.Open() && !w.Want(1.0f, 0.0f, kRun), "during the traversal: no window (the gate owns the capsule then)");
        w.Feed(false, kDt);
        Check(w.Open() && w.Opens() == 1 && w.Want(1.0f, 0.3f, kRun), "hand-back: the window opens, held stick below run speed -> game acceleration");
    }
    {
        Window w = AfterHandBack();
        bool allIn = true;
        int frames = 0;
        for (; frames < 120 && w.Open(); ++frames)
        {
            allIn = allIn && w.Want(1.0f, 0.5f, kRun);
            w.Feed(false, kDt);
        }
        const float s = float(frames) * kDt;
        Check(allIn && std::fabs(s - 0.4f) <= 2.0f * kDt && !w.Want(1.0f, 0.5f, kRun),
              "slow capsule with the stick held: the window lasts 0.4 s, then the start profile again");
    }
    {
        Window w = AfterHandBack();
        const bool a = w.Want(1.0f, 1.0f, kRun);
        w.Feed(false, kDt);
        const bool b = w.Want(1.0f, 0.9f * kRun, kRun); // at 90 % of the run speed
        w.Feed(false, kDt);
        const bool c = w.Want(1.0f, 1.0f, kRun);         // slower again: the window stays closed
        Check(a && !b && !c && !w.Open(), "the capsule at 90 % of the run speed ends the window for good");
    }
    {
        Window w = AfterHandBack();
        const bool a = w.Want(1.0f, 0.2f, kRun);
        w.Feed(false, kDt);
        const bool b = w.Want(0.0f, 0.2f, kRun); // stick released
        w.Feed(false, kDt);
        const bool c = w.Want(1.0f, 0.2f, kRun); // held again inside the 0.4 s: no new window
        Check(a && !b && !c, "a released stick ends the window (held again: the start profile)");
    }
    {
        Window w = AfterHandBack();
        Check(!w.Want(0.5f, 0.2f, kRun), "half stick (0.5) does not count as held");
    }
    {
        Window w = AfterHandBack();
        Check(!w.Want(1.0f, 0.2f, 0.0f), "no locomotion speed (other state): no window");
    }
    {
        // a mantle, the hand-back, then a climb at once: the climb waits for its own hand-back
        Window w = AfterHandBack();
        w.Feed(true, kDt);
        Check(!w.Open() && !w.Want(1.0f, 0.2f, kRun), "a new traversal inside the window closes it");
        w.Feed(false, kDt);
        Check(w.Open() && w.Opens() == 2 && w.Want(1.0f, 0.2f, kRun), "its own hand-back opens a new window");
    }
    {
        // a long feed gap counts at most maxDtS: the window is not ended by one hitch
        Window w = AfterHandBack();
        w.Feed(false, 1.0f);
        Check(w.Open() && std::fabs(w.Age() - 0.1f) < 1e-5f, "a 1 s feed gap counts as 0.1 s");
        w.Feed(false, std::nanf(""));
        Check(w.Open() && std::fabs(w.Age() - 0.1f) < 1e-5f, "a NaN feed dt counts as 0");
    }
    {
        Window w = AfterHandBack();
        w.Reset();
        Check(!w.Open() && !w.Want(1.0f, 0.2f, kRun), "Reset closes the window");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
