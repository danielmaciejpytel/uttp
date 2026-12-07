# Pack-only build of the UTPP ragdoll archive utpp_ragdoll.archive (+ utpp_ragdoll.archive.xl).
# Contents (exactly 6 files, one archive so that the rigs and the graphs cannot be installed apart):
#   the two full-replacement player skeleton rigs with the NPC ragdoll bodies (make_ragdoll_rig.py),
#   the two ArchiveXL patch entities utpp\ragdoll\utpp_ragdoll_{wa,ma}.ent (make_ragdoll_ent_patch.py),
#   player_base.animgraph with the RagdollControl node and player_locomotion.animgraph with the guarded security camera
#   transition (..\anim\ragdoll\pack_ragdoll_graph.ps1 builds and verifies both; they are copied from its stage).
# Nothing is installed; the game folder is only READ (npc_base.ent, the player rigs and the two graphs are unbundled from the game
# archives into the work dir). Output: <OutRoot>\packed\utpp_ragdoll.archive + utpp_ragdoll.archive.xl + manifest.sha256.txt.
# Refuses to reuse an existing run dir. Set UTPP_PROJECT_ROOT when running from a worktree below Build.
param(
  [string]$OutRoot = '',
  [string]$Run = ('run-' + (Get-Date -Format 'yyyyMMdd-HHmmss')),
  [string]$RawRoot = '',   # unbundled vanilla graphs (base\gameplay\anim_graphs\player_base/player_locomotion.animgraph); default: unbundled from the game
  [switch]$APose,          # also synthesize the player rigs' A-pose (ragdoll joint frames), see make_ragdoll_rig.py synth_apose
  [string[]]$Limit = @(    # angle range overrides, make_ragdoll_rig.py --limit BODY:FIELD=a,b (defaults: the shipped arm limits)
    'LeftForeArm:SwingAnglesY=20,80', 'RightForeArm:SwingAnglesY=-80,-20',
    'LeftHand:SwingAnglesZ=-20,-95', 'RightHand:SwingAnglesZ=-20,-95')
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot '..\utpp_paths.ps1')
$root = Get-UtppProjectRoot
if (-not $OutRoot) { $OutRoot = Join-Path $root 'Build\work\ragdoll-release-20261207' }
$tools = Split-Path -Parent $MyInvocation.MyCommand.Path
$wkit = Join-Path $root 'Tools\WolvenKit.CLI\WolvenKit.CLI.exe'
function Check($what) { if ($LASTEXITCODE -ne 0) { throw "$what failed ($LASTEXITCODE)" } }
function Sha($p) { (Get-FileHash -LiteralPath $p -Algorithm SHA256).Hash }
$out = Join-Path $OutRoot $Run
if (Test-Path $out) { throw "output exists, choose a new -Run: $out" }
$stage = Join-Path $out 'utpp_ragdoll'
$work = Join-Path $out 'work'
New-Item -ItemType Directory -Force $stage | Out-Null
New-Item -ItemType Directory -Force $work | Out-Null

# vanilla graphs from the game archives (read only), unless a raw root is given
if (-not $RawRoot) {
  $game = Get-UtppGameDir
  $RawRoot = Join-Path $work 'vanilla'
  New-Item -ItemType Directory -Force $RawRoot | Out-Null
  & $wkit unbundle (Join-Path $game 'archive\pc\content') -w '*gameplay\anim_graphs\player_base.animgraph' -o $RawRoot | Out-Null; Check 'unbundle player_base'
  & $wkit unbundle (Join-Path $game 'archive\pc\content') -w '*gameplay\anim_graphs\player_locomotion.animgraph' -o $RawRoot | Out-Null; Check 'unbundle player_locomotion'
}

$rigArgs = @('--stage', $stage, '--work', (Join-Path $work 'rig'), '--wkit-exe', $wkit)
if ($APose) { $rigArgs += '--apose' }
foreach ($l in $Limit) { $rigArgs += @('--limit', $l) }
python -I "$tools\make_ragdoll_rig.py" @rigArgs; Check 'rig build'
python -I "$tools\make_ragdoll_ent_patch.py" --stage $stage --work (Join-Path $work 'ent') --wkit-exe $wkit; Check 'ent patch'
& (Join-Path $tools '..\anim\ragdoll\pack_ragdoll_graph.ps1') -RawRoot $RawRoot -OutRoot (Join-Path $work 'graph') -Run 'g'
$gstage = Join-Path $work 'graph\g\utpp_ragdoll_graph\base\gameplay\anim_graphs'
$gdest = Join-Path $stage 'base\gameplay\anim_graphs'
New-Item -ItemType Directory -Force $gdest | Out-Null
foreach ($g in 'player_base.animgraph', 'player_locomotion.animgraph') { Copy-Item (Join-Path $gstage $g) $gdest }

$expected = @(
  'base\characters\entities\player\player_woman_skeleton.rig',
  'base\characters\entities\player\player_man_skeleton.rig',
  'utpp\ragdoll\utpp_ragdoll_wa.ent',
  'utpp\ragdoll\utpp_ragdoll_ma.ent',
  'base\gameplay\anim_graphs\player_base.animgraph',
  'base\gameplay\anim_graphs\player_locomotion.animgraph'
)
$staged = @(Get-ChildItem $stage -Recurse -File | ForEach-Object { $_.FullName.Substring($stage.Length + 1) })
if ($staged.Count -ne $expected.Count) { throw "stage must hold exactly $($expected.Count) files, found $($staged.Count): $($staged -join ', ')" }
foreach ($e in $expected) { if ($staged -notcontains $e) { throw "stage file missing: $e" } }

# .xl sanity: every patch resource it names is packed, every target is one of the four player entities
$xl = Join-Path $tools '..\..\plugin\UTPP\archive\utpp_ragdoll.archive.xl'
$xlText = Get-Content $xl -Raw
foreach ($e in $expected | Where-Object { $_ -like '*.ent' }) { if ($xlText -notmatch [regex]::Escape($e)) { throw ".xl does not name $e" } }
foreach ($t in 'base\characters\entities\player\player_wa_fpp.ent','ep1\characters\entities\player\player_wa_fpp_ep1.ent',
               'base\characters\entities\player\player_ma_fpp.ent','ep1\characters\entities\player\player_ma_fpp_ep1.ent') {
  if ($xlText -notmatch [regex]::Escape($t)) { throw ".xl does not name target $t" }
}

& $wkit pack $stage -o "$out\packed"; Check 'pack'
Copy-Item $xl (Join-Path $out 'packed\utpp_ragdoll.archive.xl')
$arch = Join-Path $out 'packed\utpp_ragdoll.archive'
if (-not (Test-Path $arch)) { throw "pack produced no $arch" }
& $wkit unbundle $arch -o "$out\unpacked" | Out-Null; Check 'unbundle'

$unpackedFiles = @(Get-ChildItem "$out\unpacked" -Recurse -File)
if ($unpackedFiles.Count -ne $expected.Count) { throw "unbundle returned $($unpackedFiles.Count) files, expected $($expected.Count)" }
$bad = 0
foreach ($e in $expected) {
  $a = Sha (Join-Path $stage $e)
  $u = Join-Path "$out\unpacked" $e
  $b = if (Test-Path $u) { Sha $u } else { 'MISSING' }
  if ($a -ne $b) { $bad++ }
  '{0}  staged=unpacked:{1}  {2}' -f $a, ($a -eq $b), $e
}
if ($bad) { throw "$bad file(s) differ after unbundle" }
$lines = Get-ChildItem "$out\packed" -File | Where-Object { $_.Name -ne 'manifest.sha256.txt' } |
  ForEach-Object { '{0}  {1}  {2}' -f (Sha $_.FullName).ToLower(), $_.Length, $_.Name }
$lines | Set-Content -Encoding ASCII (Join-Path $out 'packed\manifest.sha256.txt')
$lines
"PACK_OK OUT=$out"
