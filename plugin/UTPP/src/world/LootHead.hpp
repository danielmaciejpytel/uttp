// UTPP loothead: LootRange (loot prompt from the third-person view) + HeadGuard (near-camera head threshold) + InteractRange.
// Entry points for Main.cpp. Implementation: world/LootHead.cpp (natives, TPP gate, tick), world/LootRange.cpp,
// render/HeadGuard.cpp; pure logic in world/LootRangeCore.hpp and render/HeadGuardCore.hpp.
// Script side: scripts/utpp_loothead.reds (natives, heartbeat). CET: cet/utpp_loothead/init.lua (settings, kill).

#pragma once

#include <RED4ext/RED4ext.hpp>

namespace utpp::loothead
{
// Main.cpp OnLoad: stores the SDK, checks the kill files.
void Init(const RED4ext::v1::Sdk* aSdk, RED4ext::v1::PluginHandle aHandle);
// Main.cpp PostRegisterTypes (end): registers the natives and resolves RTTI. aGameValidated = the game build was validated at start-up.
void OnPostRegister(bool aGameValidated);
// True when the three parts are ready on this game build: the head guard site is resolved and validated, and the RTTI
// proof of LootRange and InteractRange passed (they patch / morph on demand, nothing is hooked). Each part is optional on
// its own: the single answers below say which one is missing.
bool Installed();
bool HeadGuardInstalled();
bool LootRangeInstalled();
bool InteractRangeInstalled();
// Main.cpp OnRunningUpdate (every frame, game thread): drives the features (also reverts when the heartbeat stops).
// aThirdPersonShown: the camera wrote a third-person pose just now; it keeps the head guard on where the heartbeat pauses (scenes).
void Tick(bool aThirdPersonShown);
// Main.cpp OnUnload: restores everything that was changed.
void Shutdown();
} // namespace utpp::loothead
