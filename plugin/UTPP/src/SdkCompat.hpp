#pragma once
// Differences between RED4ext.SDK revisions that the plugin bridges, in one place, so that the same sources build against the
// SDK for game 2.5 and against the revisions for later game builds.

#include <cstdint>

#include <RED4ext/RED4ext.hpp>

namespace utpp::sdk
{
// The plugin writes its native handlers as void(IScriptable*, CStackFrame*, T out, int64_t). Later SDK revisions declare the
// last parameter as a type pointer; the game passes one 64-bit integer argument there either way, and the handlers of the
// plugin do not read it.
template<typename T>
using Native = void (*)(RED4ext::IScriptable*, RED4ext::CStackFrame*, T, int64_t);

namespace detail
{
template<typename R, typename A, typename B, typename F>
F ThirdParameter(R (*)(A, B, F));

// The handler pointer type that CGlobalFunction::Create<T> of the SDK in use takes.
template<typename T>
using SdkNative = decltype(ThirdParameter(&RED4ext::CGlobalFunction::Create<T>));
} // namespace detail

// RED4ext::CGlobalFunction::Create for a handler of the plugin, whatever the SDK calls the handler type.
template<typename T>
RED4ext::CGlobalFunction* CreateGlobal(const char* aFullName, const char* aShortName, Native<T> aHandler)
{
    return RED4ext::CGlobalFunction::Create<T>(aFullName, aShortName, reinterpret_cast<detail::SdkNative<T>>(aHandler));
}
} // namespace utpp::sdk
