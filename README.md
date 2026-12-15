<p align="center">
  <img src="docs/media/logo.png" alt="Ultimate Third Person Project" width="820">
</p>

<p align="center"><b>Smoothest. Most responsive. Most immersive.</b><br>
Motion Matching locomotion, natural body rotation and sharp third-person aiming and combat for Cyberpunk 2077.</p>

<p align="center">
  <img src="https://img.shields.io/badge/Cyberpunk_2077-2.50_%7C_2.51-FCEE0A?style=for-the-badge&labelColor=1a1a1a" alt="Cyberpunk 2077 2.50 and 2.51">
  <img src="https://img.shields.io/badge/Phantom_Liberty-required-FF2A6D?style=for-the-badge&labelColor=1a1a1a" alt="Phantom Liberty required">
  <img src="https://img.shields.io/badge/version-0.2.5_%7C_0.2.51-00E5FF?style=for-the-badge&labelColor=1a1a1a" alt="Version 0.2.5 and 0.2.51">
</p>
<p align="center">
  <img src="https://img.shields.io/badge/RED4ext-1.31.1_%7C_1.32.0-FCEE0A?style=flat-square&labelColor=1a1a1a" alt="RED4ext 1.31.1 | 1.32.0">
  <img src="https://img.shields.io/badge/redscript-0.5.32-00E5FF?style=flat-square&labelColor=1a1a1a" alt="redscript 0.5.32">
  <img src="https://img.shields.io/badge/CET-1.38.1_%7C_1.39.2-FF2A6D?style=flat-square&labelColor=1a1a1a" alt="CET 1.38.1 | 1.39.2">
  <img src="https://img.shields.io/badge/Codeware-1.21.4_%7C_1.22.1-FCEE0A?style=flat-square&labelColor=1a1a1a" alt="Codeware 1.21.4 | 1.22.1">
  <img src="https://img.shields.io/badge/ArchiveXL-1.28.8_%7C_1.29.1-00E5FF?style=flat-square&labelColor=1a1a1a" alt="ArchiveXL 1.28.8 | 1.29.1">
  <img src="https://img.shields.io/badge/Input_Loader-required-FF2A6D?style=flat-square&labelColor=1a1a1a" alt="Input Loader">
</p>

<p align="center">
  <a href="README.pl.md">Polski</a> · <b>English</b> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#whats-new-in-025">What's new</a> ·
  <a href="#see-the-difference">See the difference</a> ·
  <a href="#features">Features</a> ·
  <a href="#requirements">Requirements</a> ·
  <a href="#how-to-report-a-problem">Report a problem</a> ·
  <a href="CHANGELOG.md">Changelog</a> ·
  <a href="#for-developers">For developers</a>
</p>

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

## Quick start

> [!NOTE]
> **Pick the package for your game version:** UTPP **0.2.5** is for Cyberpunk 2077 **2.50**, UTPP **0.2.51** is for Cyberpunk 2077 **2.51**. Both have the same functions and the same settings.
>
> Version 0.2.5 builds on the 0.2.0 movement. It adds smarter vaults and climbs that no longer pass through obstacles, a hood slide, a camera that stays attached to V, random idle animations, steadier knees and stops, no more T-pose after loading a save, a quicker straightening after turns, and a ragdoll when a vehicle hits V. It is still an early version; see the [changelog](CHANGELOG.md) and the [known issues](#known-issues-in-025): the melee guard and the fist and blade strikes look to be rebuilt in a future version. Feedback is very welcome.

1. Install the [requirements](#requirements) for your game version: RED4ext, redscript, Cyber Engine Tweaks, Codeware, ArchiveXL and Input Loader.
2. Install the UTPP package for your game version with Vortex (**Mod manager download**) or extract the archive into the game folder.
3. Start the game and load a save. V is now in third person.
4. Optional: tune it in **Mod Settings > Ultimate Third Person**.

## What's new in 0.2.5

The motion-matching databases are those of 0.2.0 with the idle animations added. Version 0.2.5 mostly changes how V deals with obstacles, legs, camera and loading, and adds the vehicle ragdoll. Version 0.2.51 is the same version for game 2.51; everything below applies to both. The full list is in the [changelog](CHANGELOG.md).

- **Vaults and climbs:** V vaults and climbs from a little farther away (a jump pressed just too early waits up to 0.4 s), vaults over a low obstacle into a drop, and climbs straight after a jump with the same animations as from the ground. If the chosen animation does not fit an obstacle, other ones are tried before the game's own plays. Vault and climb animations play to the end, the supporting hand rests on the obstacle's edge, V's legs and body are kept out of the obstacle, and she keeps facing the way she ran and quickly returns to running pace afterwards.
- **No more passing through obstacles:** when no smooth vault or slide fits (for example a block too deep to vault), V climbs onto the obstacle instead of passing through it. Low blocks that the game reports as wide, for example when you run at them at an angle, get a hurdle with the legs straight over the block.
- **Hood slide:** over a parked car the mod decides between its own slide over the hood (legs toward the car's front from either side), a hurdle and a climb onto the car. For now the slide is made for female V sprinting with empty hands or fists; in the other cases the game's own slide stays.
- **Camera:** the camera is attached to V by default, which should end V jerking against the camera on long frames. It also rises over obstacles while V vaults them, moves from her shoulder toward the centre near walls and pillars before coming closer, and the constant 4 degree turn of the drawn body is gone.
- **Jumps and landings:** the jump and landing animations change less often. Brushing the edge of a ledge plays no landing, a fall does not start a new jump animation, and each landing plays once.
- **Turns:** when you stop turning with the mouse or stick while V runs, she finishes the turn at once and runs straight.
- **Idle animations:** after standing or crouching still for 3 seconds V plays a short random idle animation, such as shifting her weight or looking around. **Neutral** is the default; **Relaxed** is a more relaxed stance with its own set. By default they also play with a weapon drawn; you can limit them to empty hands, or have V put the weapon away first.
- **Knees, stops and starts:** knees stay over planted feet, a safeguard keeps them from turning sharply, the stop animation is picked so that it starts on the planted foot, and V starts running from the guard without extra steps. When V draws, raises, aims or holsters a gun while standing, her feet stay where they are, and the bone lengths of her body are kept when a game animation pulls her joints apart.
- **Loading a save:** V stands in a relaxed idle pose until the game starts moving her, instead of the T-pose that sometimes appeared, and her pose continues when the game adds parts to her body right after loading.
- **Fists and the guard:** with no enemy within about 3 m V punches in her own direction instead of turning to the camera, the legs take the fighting stance in the guard, and the guard raises more slowly. These animations are not final; see the known issues.
- **Ragdoll when hit by a vehicle** (on by default): when a car or a motorcycle hits V, she is thrown as a physics ragdoll and gets up with a UTPP animation. It needs extra files and replaces the player skeleton files of the game; **read the [compatibility](#compatibility) notes if you use other skeleton mods.**
- **Aiming with a scope:** V now stays in third person by default, also with sniper and precision rifles. The picture inside the scope is not drawn in third person; to look through the scope, set **Perspective while aiming with a scope** to First person.
- **Perspective switches:** the change between first and third person is an instant cut by default.
- **Body visibility off:** third-person movement and melee animations now work also when **Use UTPP body visibility** is switched off.
- **Game versions:** the mod finds its places in the game by their content. On a game version it does not know, what it cannot find stays off and the game starts and runs without it. The game scripts of the mod are now in `red4ext/plugins/UTPP/scripts` and are loaded only together with the plugin.
- **File check:** UTPP checks once that its files belong together. If they do not (for example after a partial update), a message asks you to reinstall the whole mod.
- **Menu:** Mod Settings "Restore defaults" now also restores options whose default is a negative number, such as the camera height.

### New and changed settings

In **Mod Settings > Ultimate Third Person**:

- **Vehicles > Ragdoll when hit by a vehicle** - new, on by default.
- **Camera > Quick straighten after turns**, **Steadier jump and landing animations**, **Keep leg stance when drawing a gun**, **Keep V's body proportions**, **Keep V posed while loading**, **Knees over planted feet** and **Keep V's knees natural** - new, all on by default.
- **Camera > Idle animations** - new: Neutral (default), Relaxed or Off. **Idle animations with a weapon**: Also with a weapon drawn (default), Only with empty hands or Put the weapon away first.
- **Camera > Camera rise over obstacles (m)** - new; default 0.6, 0 switches it off. **Camera moves toward the centre near walls** - new, on by default.
- **Interactions** (advanced options) - new, all on by default: **Climbing straight after a jump**, **Try other climb animations**, **Vault and climb from farther away**, **Vault into a drop**, **Finish vault and climb animations**, **Hands and body stay on obstacles**, **Vault low blocks the game measures as wide**, **Finish the vault before a drop**, **Keep facing direction during vaults**, **Keep running pace after climbs**, **Climb instead of passing through** and **Hood slide by UTPP**. **Vault slide side**: Auto (default) or Game.
- **Combat > Melee guard stance** and **Fists: punch in your own direction** - new, on by default.
- **Perspective while aiming with a scope** - now Third person by default (was First person). **Animated transitions** - now off by default (was on).

The "body yaw offset" settings and the option to compensate the body turn on the camera were removed; the compensation is always on.

Some defaults change once when you update from 0.2.0; see [Updating to 0.2.5](#installation-instructions). Everything else keeps your settings.

## See the difference

Left: the game's own animations. Right: Ultimate Third Person Project. Real-time speed. Recorded with an earlier version of the mod.

| Run, slide, crouch | Aiming and shooting | Fists |
|:---:|:---:|:---:|
| <img src="docs/media/movement.gif" width="280"> | <img src="docs/media/aiming.gif" width="280"> | <img src="docs/media/fists.gif" width="280"> |

## Features

| | | |
|:---|:---|:---|
| 🏃 **Motion Matching**<br>Locomotion picked frame by frame from a large animation database. | 🔄 **Body rotation**<br>V turns naturally with the camera and the movement direction. | 🦶 **Foot placement**<br>Foot locking, plus options for firm feet, stride matching and uneven ground. |
| 🎯 **Aiming**<br>The most responsive third-person aiming and shooting in the game. | 🔫 **Recoil and grip**<br>Recoil from the game's weapon animations, left hand on the handguard, stock at the shoulder. | 🥊 **Melee**<br>Fists, knives, katanas, blunt weapons, batons, Mantis Blades and Gorilla Arms in third person, built from the game's own combat animations. |
| 🚗 **Vehicles**<br>Third-person entering and leaving of cars and motorcycles, and a ragdoll when a vehicle hits V. | ↔️ **Shoulder swap**<br>One key on keyboard and controller, assignable in Mod Settings. | 🎞️ **Animation pack**<br>UTPP animations or the game's own, switchable in the menu. |
| 🩻 **Deformation fixes**<br>Body skin recalculated for the mod's poses, plus targeted corrections for arms and forearms. | ✨ **Smooth transitions**<br>Less snapping and popping between animations. | 🧾 **Diagnostic logs**<br>Built-in logs and a report file for easy problem reports. |

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

### Current features (work in progress)

- Motion Matching-based locomotion
- Smooth sprint, stop, turn and crouch transitions
- Body rotation during movement
- Camera and movement direction coordination
- Foot-locking support to reduce visible sliding, with options for firm planted feet and a firm pivot foot in turns and stops
- Stride matching: steps shortened to the movement speed in walking, running and crouched movement (menu option)
- Feet placed on slopes, steps, stairs and curbs (menu option); fitting the steps to stairs is opt-in
- Movement animations played at V's actual speed on the ground
- Random idle animations while V stands or crouches still (Neutral or Relaxed, off in the menu)
- Vaults and climbs from a farther distance, into a drop and after a jump, with the hand and body kept on the obstacle; V climbs instead of passing through an obstacle; hood slide over parked cars (female V for now)
- Camera attached to V, rising over obstacles and moving toward the centre near walls
- Knees kept over planted feet, a leg safeguard, and a relaxed idle pose instead of a T-pose after loading a save
- Head follows the camera in Shooter mode and while strafing without aiming
- Adjustable body and head lean into turns
- The most responsive third-person aiming and shooting behavior in Cyberpunk 2077 ever created
- Improved recoil and upper-body animation blending
- Better hand, weapon and reload pose continuity, including a left-hand grip on the rifle handguard and the stock at the shoulder
- Third-person melee combat built from the game's own combat animations: fists, knives, katanas, one-handed and two-handed blunt weapons, batons, Mantis Blades and Gorilla Arms
- A guard stance between strikes, strikes that move the whole body while standing, and crouched melee poses
- Fists: V turns towards the enemy the game tracks when she strikes
- Dual wield (first version): third-person poses, aiming and recoil for two one-handed weapons
- Ground dodges with their own animations, in the direction you press
- Third-person entering and leaving of cars and motorcycles
- Ragdoll when a car or a motorcycle hits V, then a get-up animation (switch in Mod Settings)
- A check that the files of the mod belong together, with a message asking to reinstall when they do not
- A shoulder swap key (keyboard and controller, assignable in Mod Settings)
- Head look: V turns her head and eyes towards where the camera looks while standing or walking
- Body skin recalculated for the mod's poses on both V bodies instead of deforming
- A more feminine figure for female V without a weapon: sloping, set-back shoulders, arms closer to the body (can be switched off)
- V's shadow follows the third-person body, also with ray-traced shadows
- Targeted corrections for arm and forearm deformation
- Reduced snapping and popping during animation transitions
- Your choice of animations: the UTPP animations or the game's own animations with the third-person camera and body kept
- Built-in diagnostic logs for easy problem reports

UTPP combines third-person locomotion, Motion Matching, body rotation, camera coordination, aiming, recoil, weapon handling and animation transitions into one connected framework.

**The goal of UTPP is to create the most complete third-person experience possible for Cyberpunk 2077,** with movement, animation, camera behavior and combat working together naturally.

Long term, the project aims to support entire story animations, motion-matching locomotion and all major combat systems, including firearms, melee weapons, blades, fists, cyberware and other combat interactions.

The aim is not simply to make combat visible from behind V, but to make every combat system feel properly designed for third person.

**UTPP is still actively developed.** Many poses, weapons, body states and transitions still require further refinement, but the foundation is already working and continuously improving.

**If you want to help shape the Ultimate Third Person Project for Cyberpunk 2077, download UTPP, try it in your setup and share your feedback.**

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

## Animation pack

Choose the animations in **Mod Settings > Ultimate Third Person > General > Animation pack**.

- **Ultimate Third Person Project** (default) - the animations of this mod for movement, aiming, reload, melee and vehicles.
- **Game Animations** - the animations of the game itself on the third-person body. The third-person camera, the full body, the head, the crosshair and the shoulder key stay. The mod's movement, weapon poses, recoil, hand grip, shoulder and lean corrections, traversal, the authored reload, the melee clips, the vehicle entry and exit clips and Shooter mode are switched off, and the options that depend on them have no effect. V turns with the camera, as in the game.

The change works at once while V stands idle. Melee, vehicle and reload animations change at the next weapon draw, vehicle entry or reload. While V reloads, aims, fights, climbs, drives or is in a scene, the change waits until it ends. Your other settings are kept and come back when you return to the UTPP animations. The mod's archives stay installed and still replace some game resources with this pack; their UTPP entries are inactive then.

The game's animations were made for the first-person body, so with Game Animations the arm and shoulder deformations of those animations can come back - they are what the UTPP animations correct.

## Requirements

The following requirements are needed for UTPP to work correctly.

**Required game version**

- **Cyberpunk 2077 version 2.50** with UTPP **0.2.5**, or **version 2.51** with UTPP **0.2.51**
- **Phantom Liberty expansion**

> [!IMPORTANT]
> Steam, GOG and Epic update the game to the newest version. The game version is shown in the main menu. Game versions older than 2.50 are not supported.

**Required frameworks and supporting mods**

| Framework | Game 2.50 (UTPP 0.2.5) | Game 2.51 (UTPP 0.2.51) | What UTPP uses it for |
|---|---|---|---|
| **RED4ext** | 1.31.1 | 1.32.0 | loads the main UTPP plugin |
| **redscript** | 0.5.32 | 0.5.32 | the UTPP scripts |
| **Cyber Engine Tweaks** | 1.38.1 | 1.39.2 | settings, camera, body and vehicle logic |
| **Codeware** | 1.21.4 | 1.22.1 | API extensions for the UTPP scripts |
| **ArchiveXL** | 1.28.8 | 1.29.1 | additional animations and archives |
| **Input Loader** | 0.2.6 | 0.2.7 | the shoulder swap key; everything else works without it |
| **Mod Settings** (recommended) | 0.2.30 | 0.2.39 | the Ultimate Third Person page of the game's settings screen |

> [!WARNING]
> Use the column of your game version: each framework release is made for one game version, and the RED4ext and Cyber Engine Tweaks for 2.50 do not run on 2.51. Newer versions made for your game version may work, but compatibility is not guaranteed until tested.

Please install and update the required frameworks before reporting an issue with UTPP.

Do not use outdated, duplicate or mixed versions of the required frameworks. If the game fails to start or UTPP does not load, first verify that all dependencies are installed correctly and are compatible with your game version.

## Installation instructions

<details>
<summary><b>Vortex installation</b></summary>

1. Open the Files section on the [UTPP Nexus Mods page](https://www.nexusmods.com/cyberpunk2077/mods/35614).
2. Click **Mod manager download**.
3. In Vortex, install and enable UTPP.
4. Deploy your mods if Vortex asks you to do so.
5. Launch Cyberpunk 2077 and load your save.
6. Have fun!

</details>

<details>
<summary><b>Manual installation</b></summary>

1. Open the Files section on the [UTPP Nexus Mods page](https://www.nexusmods.com/cyberpunk2077/mods/35614).
2. Click **Manual download**.
3. Open the downloaded archive.
4. Extract the contents of the downloaded folder into your Cyberpunk 2077 game folder.
5. Keep the folder structure from the archive unchanged.
6. Launch Cyberpunk 2077 and load your save.
7. Have fun!

</details>

> [!CAUTION]
> When updating UTPP, remove obsolete files only when instructed by the release notes. Do not mix files from different UTPP versions.

**Updating to 0.2.5 or 0.2.51:** install the package for your game version over the version you have and let it replace every file. No file of an older version has to be removed. Do not mix files of different UTPP versions; if the files do not match, a message on the screen asks you to reinstall the whole mod. Your settings are not reset. Coming from 0.2.0, some defaults change once, at the first start: **Melee guard stance** and **Ragdoll when hit by a vehicle** are switched on, the camera is attached to V (the developer option "Camera as a separate world object" is switched off), **Perspective while aiming with a scope** becomes Third person, **Animated transitions** is switched off, and V leans into turns only when she walks or runs upright without a weapon. The mod cannot tell a value saved as the old default from one you chose, so if you had switched the ragdoll off, switch it off again in Mod Settings > Vehicles. Coming from any 0.1.x version, the settings of the mod are reset to their defaults once at the first start, as described for 0.2.0, and a message on the screen tells you when it happened. A fresh install shows no message. The two "Swap shoulder" controls are not changed.

**When your game updates from 2.50 to 2.51:** update the frameworks to the versions for 2.51 and install UTPP 0.2.51 over 0.2.5. Your settings are kept. The folder `r6/scripts/UTPP` holds only empty files since this version and may be deleted.

**Ragdoll files:** 0.2.5 adds `utpp_ragdoll.archive` and `utpp_ragdoll.archive.xl`, which replace the player skeleton files of the game (see [Compatibility](#compatibility)). To go without the ragdoll, switch it off in Mod Settings > Vehicles; the two files stay installed.

Always keep a backup of your mod setup before installing or updating UTPP.

## Troubleshooting

> [!TIP]
> Switch **Animation pack** to **Game Animations** to see whether a problem comes from the UTPP animations or from something else.

<details>
<summary><b>If UTPP does not appear to work</b></summary>

- Make sure Cyberpunk 2077 is running the supported version.
- Make sure Phantom Liberty is installed.
- Check that all required frameworks are installed and enabled.
- Make sure Vortex has deployed the installed mods.
- Check that no older UTPP files remain from a previous version. If a message on the screen says that the mod files do not match, reinstall the whole mod over the old one.
- Restart the game after installing or updating dependencies.
- Test UTPP without other third-person, animation or combat-overhaul mods if you suspect a conflict.

If the game crashes or behaves unexpectedly after an update, temporarily disable UTPP and verify that the required frameworks work correctly on their own before reinstalling the mod.

</details>

## How to report a problem

<details>
<summary><b>Use the built-in diagnostic logs</b></summary>

1. Open **Mod Settings > Ultimate Third Person > General > Diagnostic logs** and choose **On for 5 minutes**. A message on the screen tells you that the logs are on.
2. Repeat the problem in the game. The logs run for 5 minutes of gameplay (the time does not run in menus or on the pause screen) and switch themselves off. You can also set the list back to **Off** earlier. A message on the screen tells you when the logs are off and names the report file.
3. Open the folder `red4ext\logs` in the game folder. The file `utpp-report-(date).txt` lists the files to send. Zip those files and send them with a short description of what happened.

The logs contain no personal data: paths are written relative to the game folder, without your Windows user name.

**On until switched off** keeps the logs on, also after a game restart. Use it only for long test sessions and switch it off when you are done (the pose recording then keeps the last 10 minutes).

**When reporting a problem, also include:**

- Your Cyberpunk 2077 version
- Your UTPP version
- Your installed framework versions
- Your character and weapon setup
- The movement or combat state in which the issue occurred
- A screenshot or video whenever possible

Clear and reproducible reports are especially helpful when the problem only occurs with a specific weapon, pose, movement state or installed mod combination.

</details>

## Compatibility

<details>
<summary><b>Details</b></summary>

UTPP may interact with other mods that modify:

- Camera behavior
- Player locomotion
- Animation graphs
- Aiming and shooting
- Recoil
- Weapon handling
- Reload animations
- Body deformation
- Combat transitions

Compatibility with every existing mod cannot be guaranteed. If another mod changes the same systems as UTPP, disable it temporarily and test again before reporting an issue.

UTPP replaces some files of the base game.

**Ragdoll (new in 0.2.5):** `utpp_ragdoll.archive` replaces the player skeleton files `player_woman_skeleton.rig` and `player_man_skeleton.rig` (with ragdoll bodies added) and the animation graphs `player_base.animgraph` and `player_locomotion.animgraph`. A mod that replaces the same files, in particular a skeleton or ragdoll mod (for example `AMM_Props.archive`), conflicts with it, and which of them wins depends on the load order. Both files are in the archive so that they cannot be installed apart. If you need the other mod, remove `utpp_ragdoll.archive` and `utpp_ragdoll.archive.xl`; the ragdoll then does not work and the game's own knockdown plays. Switching the option off in Mod Settings does not remove the replaced files.

**Melee and reload:** UTPP also replaces three animation graphs of the base game: `player_melee.animgraph` (the parried clip is picked per attack; file `utpp_melee_parried_graph.archive`, new in 0.1.1) and `player_ranged.animgraph` and `weapon.animgraph` (the optional authored reload of the Nue pistol; file `utpp_nue_reload.archive`). Mods that replace the same graphs conflict with these files.

For the best troubleshooting results, test UTPP with the required dependencies and without additional third-person, animation or combat-overhaul mods. After confirming that UTPP works correctly, re-enable other mods one at a time to identify possible conflicts.

</details>

## Known limitations

<details>
<summary><b>Details</b></summary>

Version 0.2.5 (and 0.2.51, the same version for game 2.51) is the fifth public release of UTPP and still an early version of the project.

Some poses, weapons, body states, story animations and transitions require further refinement. Results may also vary depending on the installed character, weapon and animation setup.

Not every planned feature or combat system is fully implemented yet.

You may still encounter:

- Pose-specific deformation
- Transitions that require additional smoothing
- Differences between standing, crouching and moving states
- Weapon-specific limitations
- Two-handed weapons: the upper body can lean and shift slightly when aiming starts or ends
- Animation behavior affected by other installed mods
- Arm and shoulder deformation when the Game Animations option is used
- Features planned for future releases but not yet fully implemented (for example the melee guard and strikes, hammers, the monowire, finishers and takedowns, which keep the game's animations)

The project is being developed in stages, with continued focus on movement quality, animation continuity, body deformation and combat integration.

</details>

## Known issues in 0.2.5

<details>
<summary><b>Details</b></summary>

These problems are known in versions 0.2.5 and 0.2.51 and are planned to be fixed in the next updates. You do not need to report them. Changes since 0.2.0 are listed in the [changelog](CHANGELOG.md). The list includes the known issues of 0.2.0 that still apply; they have not all been checked again.

- **Melee guard and strikes:** the guard stance and the strikes with fists, Mantis Blades and Gorilla Arms do not look good enough yet and are to be rebuilt, or changed completely, in a future version. Leg movement in the guard and when starting to run from it was improved, but the animations themselves stay as they are
- Ragdoll when hit by a vehicle: tested in the game only with male V and a car. Female V and motorcycles have not been tested in the game. While V gets up, a hand or finger can briefly sink about 1 cm into the floor, most visibly in two of the eight falls that were measured; in the first moments of getting up a finger can pass under the floor
- Ragdoll: the archive replaces the player skeleton and two animation graphs, so it can conflict with other skeleton or ragdoll mods (see [Compatibility](#compatibility)); the load order decides which one works
- Hood slide: the mod's own slide exists only for female V, sprinting with empty hands or fists. In all other cases (male V, a weapon in hand, other speeds) the game's own slide over the car plays
- Vaults and climbs: these options are new and were checked mostly on a test board. On some obstacles, angles or speeds the game's own vault or climb can still play, and with a weapon drawn the hand may not rest on the obstacle's edge. After a vault or climb in a sprint or a walk the body can slide a little when you run on
- Idle animations: a few of the animations can deform the neck or the shoulder slightly
- Knees: the safeguards reduce sharp knee turns, but a knee can still bend sharply for single frames, for example going down stairs
- Quick straighten after turns: it can add a little deformation of the elbow or shoulder in some states
- Aiming: during camera jerks and fast turns the muzzle can trail the crosshair a little more, because the aim is smoothed
- Head follows the camera: V's neck can deform more, mainly with male V (the option can be switched off)
- Feet: V can change the leading leg more often when starting to move; some turns and quick aimed left and right taps can show larger foot corrections or sliding, mostly with male V
- Firm feet in turns and stops: male V's turn while running can look slightly worse
- Natural body turn while aiming on the move: the feet can slide more on some starts, and some wide direction changes are handled less well
- Rare game crash a few seconds after loading a save in which V sits on a vehicle; loading again works
- Knife: when the next strike of a combo starts late while V walks, the arms can snap between the two strikes
- Mantis Blades and Gorilla Arms: drawing them plays the game's own animation
- Hammers, the monowire, finishers and takedowns keep the game's animations
- Dual wield is a first version: the reload uses a basic animation and the stance still needs polish
- Feminine figure: it shows while female V stands and moves without a weapon. With a weapon drawn, while climbing or vaulting and in the animations the game plays itself the previous figure is used; the change between the two takes a quarter of a second
- Aiming with a scope: in third person (the default) the picture inside the scope is not drawn. With First person chosen instead, the view stays in first person for about a second after you stop aiming
- Mirrors: in third person a mirror, for example in V's apartment, can show V without a face or head, or with the wrong hair
- Two-handed weapons: V leans far forward while moving, and some rifle stocks do not reach the shoulder; the upper body can lean and shift slightly when aiming starts or ends
- Shotguns, sniper and precision rifles and heavy machine guns have no UTPP recoil animation yet
- Reloads: in some rifle reloads the elbow of the supporting arm can swing sharply for a single frame
- Head look: with the camera far behind V's shoulder the head turns close to its limit and can look stiff
- Sprint dashes use short dodge animations and can look stiff
- Steps in the terrain higher than about 30 cm can interrupt the run animation for a moment
- Sliding over a car hood with a weapon drawn (the game's slide): the upper body can lean back
- Vehicles: when leaving some cars the lower leg can dip into the door sill and the pose can shift briefly
- Motorcycle in the first-person camera: the arms and torso can look distorted
- Scenes and dialogues stay in third person by default and play the game's own animations, which were made for the first-person view: V's body can look distorted in some of them. Switch on "First person in scenes and dialogues" to see them in first person

</details>

## Shout outs

Special thanks to the Cyberpunk 2077 modding community and to everyone creating tools, documentation, research and resources that make projects like UTPP possible.

Thanks to the creators of the licensed animation content and the technical references behind UTPP (see [License and credits](#license-and-credits)).

**Thank you to everyone who downloads UTPP, tests it, reports issues, shares feedback or supports the project. Your support helps make continued development possible.**

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

# For developers

## Repository layout

- `plugin/UTPP/` - the mod itself.
  - `src/` - the RED4ext plugin (`UTPP.dll`, C++20, Windows/MSVC).
  - `scripts/` - redscript (`.reds`) game scripts.
  - `cet/` - Cyber Engine Tweaks mods (Lua).
  - `archive/`, `archive-src/`, `input/` - ArchiveXL resources and the Input Loader key definition.
  - `tests/` - offline tests of the plugin logic.
- `tools/` - Python tools (with a few PowerShell helpers) for animation processing, data baking, testing, installation and release packaging.
- `ue/` - Unreal Engine export scripts.

## AI disclosure

<details>
<summary><b>Details</b></summary>

UTPP is designed and directed by its author. Generative AI was used in its making:

- Code: most of the plugin, scripts and tools were written with AI coding agents under the author's direction
- Animation: some transition, vehicle-exit and melee clips were generated locally with NVIDIA Kimodo and MotionBricks
- Mod page: the logo, the trailer and the mod page description were made with the help of AI
- Not used in the mod: AI voices, AI textures or AI translations. The Polish README was translated with AI assistance.
- Nothing in the download is taken or derived from other mods without permission or a license

</details>

## License and credits

Ultimate Third Person Project is (c) Daniel Maciej Pytel. All rights reserved except where a third-party license says otherwise.

- **Animation data.** The motion-matching databases, overlays, traversal and lean tables shipped with UTPP are original work. They are based on licensed GASPALS 1.2 content by Polygon Hive, then heavily modified, extended, tuned and blended with the game's own animations for Cyberpunk 2077. The GASPALS content was used under a purchased license.
- **Generated clips.** Some transition, vehicle-exit and melee animation clips were generated locally with NVIDIA Kimodo and NVIDIA MotionBricks (models licensed by NVIDIA Corporation under the NVIDIA Open Model License and the NVIDIA Open Model Agreement, respectively). No NVIDIA model is included.
- **Content derived from Cyberpunk 2077.** Weapon recoil profiles and animation clips, graphs and resource patches built from or for the animations and resources of Cyberpunk 2077 and its Phantom Liberty expansion (c) CD PROJEKT RED are derived from game content. They do not contain the game and work only together with a legitimate copy of it.
- **Open-source code (MIT)** used in `UTPP.dll`: RED4ext.SDK (c) 2020 - present Octavian Dima (plugin API headers); cyberpunk-vr-port (c) 2026 dariulone (logic and memory offsets for arming the player animation were adapted from it); Motion-Matching (c) 2021 Daniel Holden (inertialization and motion matching algorithms re-implemented from it). The full license texts are in [`THIRD_PARTY_NOTICES.txt`](THIRD_PARTY_NOTICES.txt) and ship with every release.

Not affiliated with or endorsed by CD PROJEKT RED, Epic Games, Polygon Hive or NVIDIA.

## Author

Daniel Maciej Pytel
