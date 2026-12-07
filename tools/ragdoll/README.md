# Ragdoll archive

`utpp_ragdoll.archive` (+ `utpp_ragdoll.archive.xl`, source in `plugin/UTPP/archive`) is one archive with six files:

| file in the archive | made by |
| --- | --- |
| `base/characters/entities/player/player_woman_skeleton.rig`, `player_man_skeleton.rig` | `make_ragdoll_rig.py` (the game's player rigs with the 22 ragdoll bodies of the NPC rig added) |
| `utpp/ragdoll/utpp_ragdoll_wa.ent`, `utpp_ragdoll_ma.ent` | `make_ragdoll_ent_patch.py` (entity patches that add the engine ragdoll component, delivered by the `.xl`) |
| `base/gameplay/anim_graphs/player_base.animgraph`, `player_locomotion.animgraph` | `tools/anim/ragdoll/pack_ragdoll_graph.ps1` (ragdoll control node; guarded security camera transition) |

The rigs and graphs replace game files, so the archive conflicts with other mods that replace the same files. The rigs and graphs belong
together; keep one archive so that they cannot be installed apart. The get-up clips ship separately as
`red4ext/plugins/UTPP/data/utpp_getup_{man,woman}.utpptrav` (built by `tools/mmbake/getupbake.py`).

## Rebuild

From a working copy inside the project folder (set `UTPP_PROJECT_ROOT` to the project folder when the working copy is below `Build`):

```
powershell -NoProfile -ExecutionPolicy Bypass -File Source\tools\ragdoll\pack_ragdoll.ps1 -Run <new-run-name>
```

The run writes to `Build\work\ragdoll-release-20261207\<run>`: `packed\utpp_ragdoll.archive`, `packed\utpp_ragdoll.archive.xl` and
`packed\manifest.sha256.txt`. It reads the game folder only (unbundles the vanilla graphs, the NPC base entity and the player rigs),
checks every conversion step with a round trip, packs the six staged files, unbundles the result and compares the hashes.
The default arm limits of the rig are the shipped ones (`-Limit`); `-APose` is optional and off.

After a rebuild copy the archive to `Data\release_assets` (the folder `make_release.py` searches by content)
and update the size and SHA-256 pins of `utpp_ragdoll.archive` in `tools/release/make_release.py`
(and the pin of the `.xl` when it changed).

Checks: `python -I -B Source\tools\release\test_make_release.py` (ship lists, pair guard, texts).
