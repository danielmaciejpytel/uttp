# Changelog

Changes of Ultimate Third Person Project, newest version first.

## 0.2.51 - 2026-12-15

For Cyberpunk 2077 2.51 with Phantom Liberty. It is version 0.2.5 for the new game version: the functions, the settings and the defaults are the same. For game 2.50 use 0.2.5.

Requirements: RED4ext 1.32.0, redscript 0.5.32, Cyber Engine Tweaks 1.39.2, Codeware 1.22.1, ArchiveXL 1.29.1, Input Loader 0.2.7 and Mod Settings 0.2.39. The framework versions for game 2.50 do not run on 2.51.

**Updating:** update the frameworks first, then install 0.2.51 over the version you have and let it replace every file. Coming from 0.2.5 your settings are kept and nothing changes. Coming from 0.2.0 or older, read the notes of 0.2.5 below; they apply here too.

## 0.2.5 - 2026-12-15

For Cyberpunk 2077 2.50 with Phantom Liberty; for game 2.51 use 0.2.51. The requirements are the same as for 0.2.0: RED4ext 1.31.1, redscript 0.5.32, Cyber Engine Tweaks 1.38.1, Codeware 1.21.4, ArchiveXL 1.28.8, Input Loader 0.2.6 and Mod Settings 0.2.30.

**Updating:** install 0.2.5 over the version you have and let it replace every file. No file of an older version has to be removed. 0.2.5 does not reset your settings. Coming from 0.2.0, some defaults change once at the first start (see Changed). Coming from any 0.1.x version, the settings are reset once to their defaults, as in 0.2.0. The new ragdoll replaces the player skeleton files of the game; see Notes.

### Added

- **Ragdoll when hit by a vehicle** (Vehicles, on): when a car or a motorcycle hits V, she is thrown as a physics ragdoll and gets up with a UTPP animation. Without the ragdoll files, or with the option off, the game's own knockdown plays. Files: `utpp_ragdoll.archive`, `utpp_ragdoll.archive.xl` and the get-up data.
- **Idle animations** (on, Neutral): after V has stood or crouched still for 3 seconds she plays a short random idle animation. **Idle animations** can be Neutral, Relaxed (a more relaxed standing pose with its own set) or Off. **Idle animations with a weapon**: Also with a weapon drawn (default), Only with empty hands, or Put the weapon away first (V puts the weapon away after 3 seconds of standing still, not in combat, in a vehicle or in a scene, and never draws it again by herself).
- **Hood slide by UTPP** (on): over a parked car the mod decides between its own slide over the hood (legs toward the car's front from either side), a hurdle and a climb onto the car. The mod's slide exists for female V sprinting with empty hands or fists; otherwise the game's slide stays.
- **Climb instead of passing through** (on): when no smooth vault or slide fits an obstacle, V climbs onto it instead of passing through it.
- **Vault and climb from farther away** (on): a jump pressed at a low obstacle that is still a little too far waits up to 0.4 s so that the game can vault or climb it.
- **Vault into a drop** (on) and **Finish the vault before a drop** (on): V vaults a low obstacle with no floor behind it, and the vault animation plays on until her legs have cleared the obstacle.
- **Climbing straight after a jump** (on) and **Try other climb animations** (on): a climb or vault right after a jump uses the same animations as one from the ground, and other animations are tried before the game's own plays.
- **Finish vault and climb animations** (on): the whole animation plays until V has landed, also when the game ends the move early. Jumping, turning away, using a weapon, a slide, a dodge, crouching and a long fall still end it.
- **Hands and body stay on obstacles** (on): the supporting hand rests on the obstacle's edge and V's legs and body are kept out of it. The foot may move up to 25 cm and the leg swing is limited to 36 degrees for this.
- **Vault low blocks the game measures as wide** (on): a hurdle with the legs straight over the block.
- **Keep facing direction during vaults** (on) and **Keep running pace after climbs** (on).
- **Vault slide side** (Auto): the game's slide is mirrored when the legs would swing into a wall beside the obstacle.
- **Camera rise over obstacles (m)** (0.6): the camera rises while V vaults an obstacle, about twice as much into a drop; 0 switches it off. **Camera moves toward the centre near walls** (on).
- **Quick straighten after turns** (on): when you stop turning with the mouse or stick while V runs, she finishes the turn at once and runs straight.
- **Steadier jump and landing animations** (on): brushing the edge of a ledge plays no landing, a fall does not start a new jump animation, each landing plays once, and the move after a vault or climb is not cut short.
- **Knees over planted feet** (on) and **Keep V's knees natural** (on): the knee stays over the planted foot, and a safeguard limits how far a knee turns beyond the animation.
- **Keep V posed while loading** (on): after a save loads, V stands in a relaxed idle pose until the game starts moving her, and her pose continues when the game adds parts to her body right after loading.
- **Keep V's body proportions** (on): the bone lengths of the spine, neck, head, legs and arms are not stretched when a game animation pulls V's joints apart.
- **Keep leg stance when drawing a gun** (on): while V stands still, her feet stay put when she draws, raises, aims, lowers or holsters a gun.
- **Melee guard stance** (on) and **Fists: punch in your own direction** (on).
- **File check:** UTPP.dll, the game scripts and the Cyber Engine Tweaks files carry one shared id. If they do not match, or the DLL did not load, a message asks you to reinstall the whole mod (a different message appears when only the game scripts did not load).

### Changed

- **Aiming with a scope** stays in third person by default, also with sniper and precision rifles (Perspective while aiming with a scope: Third person, was First person). The picture inside the scope is not drawn in third person.
- **Animated transitions** between first and third person are off by default (was on): every switch is an instant cut.
- **Lean into turns** works by default only while V walks or runs upright without a weapon (was also with a weapon, while aiming and crouched). The developer option `mm.leanCoverage` brings the wide range back.
- **Game versions:** the plugin recognises the game by its code instead of one exact version number and looks up unknown builds through the game's address table. What it cannot find or check stays off, and the game starts and runs without it. A message on the screen says so.
- **Script folder:** the game scripts are in `red4ext/plugins/UTPP/scripts` and are loaded only together with the plugin. The files in `r6/scripts/UTPP` are empty now, and that folder may be deleted.
- **Camera attached to V** by default: the camera is no longer a separate world object, which ends V jerking against the camera on long frames. The turn of V's body is always taken out of the camera; the switch for that compensation was removed. "Camera as a separate world object" is a developer option and is now off by default.
- The constant turn of V's drawn body against the camera (4 degrees for female V) was removed, together with its settings.
- **Stops:** the stop animation is picked so that it starts on the planted foot, and a fresh foot lock follows a toe that is still sliding.
- **Fists and guard:** with no enemy within about 3 m V punches in her own direction; near an enemy she turns toward them. While V blocks and turns the camera she steps in place. The guard raises over 0.45 s (was 0.25 s). In the standing guard the legs take the fighting stance and V steps into and out of it. Starting to run from the guard releases a step that is still on its way.
- **Camera:** the trigger of the move toward the centre scales with the length of the camera boom; near a wall at a sprint the camera moves in earlier. The camera rises more over a vault into a drop.
- The shadow stand-in mesh of the hairstyle is switched off while the third-person head is worn.
- Mod Settings "Restore defaults" restores options whose default is a negative number (for example the camera height).
- **Defaults changed once** when you update from 0.2.0 (only if the saved value is still the old default): Melee guard stance on, Ragdoll when hit by a vehicle on, the camera attached to V, Perspective while aiming with a scope: Third person, Animated transitions off, lean into turns only without a weapon.

### Fixed

- **Loading a save:** V no longer shows the T-pose for a moment after loading.
- **Body visibility off:** with "Use UTPP body visibility" switched off, the third-person movement and melee animations stayed off too, so the game's first-person fist animations played on V's body. They work now with the option on or off.
- **Knees:** the knee of a planted foot no longer turns inwards when V stops or stands, and the knee turn is limited when a guard foot is released.
- **Legs in the guard:** the legs no longer take extra steps or twist the knee between a standing strike and the guard.
- **Jumps:** a one-frame jump of V against the camera and pose drops on out-of-order frame stamps were removed.
- **Vaults:** running toward the camera over a low obstacle no longer sends the obstacle scan behind V; a climb after a jump that stops at a wall is planned with the approach speed; the take-off clip is kept when a running jump stops at a wall.
- **Ragdoll:** the hands stay above the floor while the get-up blends from the ragdoll pose, and the melee guard and the idle animations stay off while V gets up after a knockdown.

### Notes

- The ragdoll files replace four game files: the player skeleton files `player_woman_skeleton.rig` and `player_man_skeleton.rig` and the animation graphs `player_base.animgraph` and `player_locomotion.animgraph`. They can conflict with other skeleton, ragdoll or player animation mods (for example `AMM_Props.archive`). The archive and its `.xl` file ship together. To use such a mod, remove both files; the game's own knockdown then plays. The option in Mod Settings does not remove them.
- A saved "ragdoll off" cannot be told from the old default, so it is switched to "on" once. Switch it off again in Mod Settings > Vehicles if you want it off.
- The motion-matching databases are those of 0.2.0 with the idle animations added. New data files: the ragdoll get-up data, the hood slide data.
- The settings of 0.2.0 are kept. The "Swap shoulder" controls are not changed.

### Known issues

See [Known issues](README.md#known-issues-in-025) in the readme.

## 0.2.0 - 2026-11-25

For Cyberpunk 2077 2.5 with Phantom Liberty. The requirements are the same as for 0.1.2: RED4ext 1.31.1, redscript 0.5.32, Cyber Engine Tweaks 1.38.1, Codeware 1.21.4, ArchiveXL 1.28.8, Input Loader 0.2.6 and Mod Settings 0.2.30.

**Updating:** install 0.2.0 over the version you have and let it replace every file. No file of an older version has to be removed. Coming from any 0.1.x version, the settings of the mod are reset to their defaults once at the first start (see Changed); a fresh install shows no message.

### Added

- **Feet on uneven ground** (on): V's feet are placed on slopes, steps, stairs and curbs, the legs bend and the hips lower to match.
- **Firm feet in turns and stops**, **Planted feet keep their direction** and **Firm pivot foot in turns on the spot** (all on).
- **Stride matching** (on): V's steps are shortened to her speed in the walking, running and crouched movement loops.
- **Fit steps to stairs** (off): shorter, quicker steps on stairs at the same speed. At walking and running pace a step still spans two to four stairs. It needs Feet on uneven ground and Stride matching.
- **Head follows the camera** (on): in Shooter mode and while strafing without aiming, the head and neck turn and tilt towards the camera, up to 45 degrees to the side, then the upper body follows.
- **Natural body turn while aiming on the move** (on): after V has turned to the crosshair, her legs and hips keep their own direction and turn with her steps; the upper body and the weapon stay on the crosshair.
- **Gamepad stick speed** (Advanced): Walk or run (default) or Follows the stick.
- **Body lean** and **Head lean** are now options in Mod Settings.

### Changed

- **Animation selection** behaves more like a full motion-matching reference, with more protection against animations flickering between each other.
- **Playback speed:** on the ground the movement animations follow V's actual speed, including crouched movement. The movement predicted for picking animations is shaped for starts, stops, gait changes, turns, strafing, crouching, aiming, stairs, jumps and landings.
- **Turns:** in 180-degree turns on the move the body turns the same way as the turn animation, the turn steering follows only the active animation, and the knees follow the direction of the hips.
- **Stops and crouch:** less forward overshoot and a firmer foot plant when stopping; a different choice of the crouched stop, and a floating foot is lowered at the end of it.
- **Dodges:** the direction is taken relative to the character, the dodge animation is turned towards the travel direction (up to 90 degrees), and the animation is kept while V faces away from the travel direction.
- **Lean:** much lighter by default (body and head 0.2; before 0.85 and 0.9). It now also works with a weapon drawn, while aiming (body only) and while crouched.
- **Walking:** the walk toggle speed is 1.9 m/s by default (was 1.6).
- **Gamepad:** by default a stick pushed less than about two thirds of the way gives a steady walk, further gives a full run, and crouching uses the full crouch speed. This changes how fast V moves; Follows the stick restores the analog speed.
- **Aiming:** the barrel is also corrected sideways towards the crosshair; the upper body is steadier while V turns and during camera jerks; a change of direction while aiming and moving can play a turn animation from 10 degrees; quick left and right taps stay on turn-step animations with firmer feet.
- Moving forward while aiming is faster (3.85 m/s, was 3.3), with sideways and backwards movement scaled to it.
- The supporting hand stays on two-handed weapons and the pistol, for example in an aimed slide or while crouched.
- If the mod pauses itself to protect the frame rate while a ranged weapon is drawn, the weapon pose is kept.
- **Shooter mode** (still off by default) holds each direction animation for a minimum time.
- The body height is smoothed when V moves over bumpy ground.
- Male V's drawn body is no longer turned 4 degrees against the camera by default; female V keeps 4 degrees.
- **All settings of the mod are reset to their defaults once**, at the first start after updating from 0.1.x, because 0.2.0 changes the movement and its defaults. A message on the screen tells you when it happened: "The default settings of Ultimate Third Person Project were restored because of major changes in the mod. Have a good game!" The two "Swap shoulder" controls are not changed. This happens once: afterwards your settings are kept as before.

### Fixed

- **Lean:** in Shooter mode and while facing the aim, V no longer rolls along the wrong axis.
- **Feet:** smaller foot correction peaks on reversals and run stops.
- **Walls:** sprinting into a wall, or being pinned against it, holds the idle pose instead of flickering between turn animations.
- **Dodge:** the direction warping no longer twists V's body during a dodge; this mattered most at 30 FPS.
- **Weapons:** drawing, holstering or changing the weapon type blends into the new pose without overshooting.
- **Camera:** curbs and stair steps should no longer switch the camera into its fast-fall mode.
- **Elevators and moving platforms:** V should no longer play jump or fall animations during the ride, and the camera and body height should ride with the cabin.
- **Mod Settings:** the lists should now show a readable label for every value.

### Notes

- The motion-matching databases and the lean and traversal data are the same as in 0.1.2. No new climbing or vaulting behaviour is switched on in this version.

### Known issues

See [Known issues](README.md#known-issues-in-020) in the readme.

## 0.1.2 - 2026-11-15

For Cyberpunk 2077 2.5 with Phantom Liberty. Tested with RED4ext 1.31.1, redscript 0.5.32, Cyber Engine Tweaks 1.38.1, Codeware 1.21.4, ArchiveXL 1.28.8, Input Loader 0.2.6 and Mod Settings 0.2.30.

**Updating:** install 0.1.2 over the version you have and let it replace every file. No file of an older version has to be removed. Settings are kept when you come from 0.1.1; coming from 0.1.0 they are reset to their defaults once (see 0.1.1).

### Added

- **Feminine figure for female V:** while V stands and moves without a weapon her shoulders slope down and sit further back, her arms hang closer to the body and her head sits about 2 cm lower, so the neck looks shorter and the shoulder line softer. Hips, chest and legs are not changed.
- New option **"Feminine figure (female V)"** in the Camera section of the mod menu (next to "Shoulder width"), on by default. Switch it off to get the figure of 0.1.1 back.

### Notes

- The figure is applied to the poses the mod sets for unarmed standing and movement. With a weapon drawn, while climbing or vaulting and in the animations the game plays itself (scenes, vehicles, finishers) the figure of 0.1.1 is used. The change between the two takes a quarter of a second.
- Male V is not changed.

## 0.1.1 - 2026-11-15

For Cyberpunk 2077 2.5 with Phantom Liberty. Tested with RED4ext 1.31.1, redscript 0.5.32, Cyber Engine Tweaks 1.38.1, Codeware 1.21.4, ArchiveXL 1.28.8, Input Loader 0.2.6 and Mod Settings 0.2.30.

**Updating from 0.1.0:** install 0.1.1 over 0.1.0 and let it replace every file. No file of 0.1.0 has to be removed. At the first start of 0.1.1 the settings of the mod are reset to their defaults once (see Changed).

### Added

- **Melee weapons in third person:** knives, katanas, one-handed blunt weapons, batons and two-handed blunt weapons - light combos, strong attacks, block, strikes while walking, sprint attacks and crouched attacks.
- **Mantis Blades:** light combo, strong attack, safe attack, guard, block and strikes while moving.
- **Gorilla Arms:** the third-person fist strikes and the guard.
- **Fists:** a guard stance between punches, a new heavy third punch, standing strikes that move the hips and legs too, and a turn towards the enemy the game tracks when V strikes.
- **Dual wield (first version):** third-person ready pose, aim and hip-fire stance for two one-handed weapons; the left weapon has its own recoil.
- **Ground dodges** with their own animations. The dodge now goes in the direction you press.
- New file `utpp_melee_parried_graph.archive`: it replaces the base-game graph `player_melee.animgraph`, so that the game picks the parried animation that belongs to each attack. It conflicts with other mods that replace that graph.

### Fixed

- **Animation pack "Game Animations":** V no longer stands frozen in one pose. The game's own animations now play on the third-person body.
- **Shadow:** the whole body casts its shadow again, also with ray-traced shadows, and the shadow follows the third-person pose. A small arc of shadow next to male V's head is gone.
- **Movement with keyboard and mouse:** far fewer abrupt animation changes on quick direction changes, strafing and 180-degree turns; smoother starts from a crouch; much smaller hip jumps when an animation changes.
- **Movement:** the mod's movement no longer stays switched off for the rest of a session after a single slow frame.
- **Slide:** the body no longer twists sharply when a slide changes to another variant.
- **Small steps and drops** in the terrain (up to about 30 cm) no longer interrupt the run or sprint animation.
- **Reloads:** pistol and revolver reloads while walking or starting to move, and submachine gun and rifle reloads, no longer twist the arms or pull the shoulders in.
- **Hip fire** with a light machine gun no longer shows the first-person arm pose before the first shot.
- **Two-handed weapons:** the shoulders stay close to their normal width when V stops, and when V aims a two-handed pistol while crouched.
- **Legs** no longer twist when V stops or starts with a weapon drawn.
- **Melee:** the pose after a strike and after putting a melee weapon away is no longer shrunk; no single frame with wide arms at the start of a punch; blocking with a blunt weapon keeps the elbow in place.
- **Vaulting over a vehicle:** the shoulders keep their width.
- **Head look:** the neck no longer twists too far against the chest when V starts to run.
- **Skin and muscles:** the body skin is recalculated in more situations (arm cyberware, entering and leaving vehicles, forearms and lower legs).
- **Settings:** stored values now reach every option.

### Changed

- The fist guard is on by default.
- "Reload animation during Shinobi bonus" is on by default.
- Scenes and dialogues stay in third person by default: "First person in scenes and dialogues" is off.
- The camera sits further to the side of V by default: the shoulder offset is 1.0 m (was 0.5 m).
- V's body is turned less against the camera by default: the body yaw offset is 4 degrees (was 8) and the run hip trim 2 degrees (was 5).
- "Hide first-person shadow proxy" is off by default (it removed part of the shadow with ray-traced shadows).
- **All settings of the mod are reset to their defaults once**, at the first start of 0.1.1, because the defaults and the way several options work changed. A message on the screen tells you when it happened. The two "Swap shoulder" controls (keyboard key and controller button) are not changed. This happens once: afterwards your settings are kept as before.
- Three options that had no effect are no longer shown in the menu: "Head follows turns", "Transition time (s)" and "Start in the last used view". No option was renamed.

### Known issues

See [Known issues](README.md#known-issues-in-020) in the readme (the list of the current version).

## 0.1.0 - 2026-11-13

First public release: Motion Matching locomotion, body rotation, foot locking, third-person aiming and shooting with recoil and weapon grip, fists, entering and leaving vehicles, shoulder swap, the animation pack choice, skin recalculation for the mod's poses and built-in diagnostic logs.
