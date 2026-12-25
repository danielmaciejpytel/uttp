#include "SoleTurnNatives.hpp"

#include "PluginLog.hpp"
#include "SdkCompat.hpp"
#include "SoleTurnRuntime.hpp"

#include <RED4ext/RED4ext.hpp>
#include <RED4ext/Scripting/Stack.hpp>

#include <atomic>

namespace utpp::soleturnnatives
{
namespace
{
namespace rt = soleturnruntime;

void Native_SetAngle(RED4ext::IScriptable*, RED4ext::CStackFrame* aFrame, bool* aOut, int64_t)
{
    int32_t body = -1;
    mm::soleturn::Shoe shoe;
    RED4ext::GetParameter(aFrame, &body);
    RED4ext::GetParameter(aFrame, &shoe.angle);
    RED4ext::GetParameter(aFrame, &shoe.flat);
    RED4ext::GetParameter(aFrame, &shoe.tipCm);
    aFrame->code++;
    const rt::Set set = rt::SetShoe(body, shoe);
    static std::atomic<bool> s_refused{false};
    if (set == rt::Set::Changed)
        shoe = rt::ShoeOf(body);
    if (set == rt::Set::Changed || (set == rt::Set::Refused && !s_refused.exchange(true, std::memory_order_relaxed))) // refused: once per session
        pluginlog::LogInfo("UTPPSetSoleAngle(%d, %.2f, %.2f, %.2f) -> %d", body, shoe.angle, shoe.flat, shoe.tipCm, set == rt::Set::Changed ? 1 : 0);
    if (aOut)
        *aOut = set != rt::Set::Refused;
}

void Native_SetOn(RED4ext::IScriptable*, RED4ext::CStackFrame* aFrame, bool* aOut, int64_t)
{
    bool on = true;
    RED4ext::GetParameter(aFrame, &on);
    aFrame->code++;
    if (rt::SetOn(on))
        pluginlog::LogInfo("UTPPSetSoleTurn(%d)", on ? 1 : 0);
    if (aOut)
        *aOut = rt::On();
}

void Native_Status(RED4ext::IScriptable*, RED4ext::CStackFrame* aFrame, RED4ext::CString* aOut, int64_t)
{
    aFrame->code++;
    char line[320];
    rt::Describe(line, sizeof(line));
    if (aOut)
        *aOut = RED4ext::CString(line);
}
} // namespace

void RegisterNatives()
{
    auto* rtti = RED4ext::CRTTISystem::Get();
    const RED4ext::CBaseFunction::Flags flags = {.isNative = true, .isStatic = true};
    auto* f0 = utpp::sdk::CreateGlobal("UTPPSetSoleAngle", "UTPPSetSoleAngle", &Native_SetAngle);
    f0->flags = flags;
    f0->AddParam("Int32", "body");
    f0->AddParam("Float", "angleDeg");
    f0->AddParam("Float", "flatDeg");
    f0->AddParam("Float", "tipCm");
    f0->SetReturnType("Bool");
    rtti->RegisterFunction(f0);
    auto* f1 = utpp::sdk::CreateGlobal("UTPPSetSoleTurn", "UTPPSetSoleTurn", &Native_SetOn);
    f1->flags = flags;
    f1->AddParam("Bool", "on");
    f1->SetReturnType("Bool");
    rtti->RegisterFunction(f1);
    auto* f2 = utpp::sdk::CreateGlobal("UTPPSoleTurnStatus", "UTPPSoleTurnStatus", &Native_Status);
    f2->flags = flags;
    f2->SetReturnType("String");
    rtti->RegisterFunction(f2);
}
} // namespace utpp::soleturnnatives
