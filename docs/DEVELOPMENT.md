# Development

## Build and test

```powershell
cmake -S . -B build -A x64 -DMOD_BUILD_NUMBER=0
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
python tools/audit.py
```

The build uses the installed MSVC/SDK selected by CMake. It has no dependency
on a game installation, local reverse-engineering tools or downloaded game data.
Release assertions remain enabled in tests. Compiler paths are mapped to relative
paths, and packaging rejects user-profile paths in DLLs.

Format first-party C++ with `clang-format -i` using the repository configuration.
Keep behavioral tests in `tests/`; add a case to the owning domain rather than
creating a script for an individual development session.

| Test domain | Responsibility |
| --- | --- |
| production | Suspension sag, landing, cargo, service brakes and idle stability |
| terrain | Tire envelope, bump rotation bounds, finite slope parking and creep |
| steering / sidehill | Pivot, reverse turns, bank recovery and gravity reference |
| rider / balance | Pitch targets, air control, rider motion and governed wheelies |
| modes | Presets, speed governors and gravity-relative opposite-turn limits |
| feedback | Disabled-vehicle stops, uncommanded wheelie recovery and loaded braking |
| controls | Pad mapping, deadzones, native stop flags, pose math and crash selection |
| bridge | Memory layouts, query ABI, velocity commit, wheel cache and restoration |
| input_host | Simulated pad release and physical controller restoration |
| runtime_smoke | DLL dependencies, exports and invalid ABI rejection |
| hook | Relocation and restoration of supported native entry prologues |

The suites share `tests/support/simulation.hpp`. Parameter sweeps cover supported
30/60/120 Hz steps and distinct boundary conditions. They do not compare against
historical builds or test discarded development scripts. Simulations cannot
validate the entire game's animation, graphics or event lifetime behavior.

## Runtime structure

`DSDevHost` owns the two permanent vehicle hooks and a current-user-only local
named pipe. Plugins receive the ABI in `src/runtime/sdk.hpp`. Callback gates drain
clients before unloading their DLLs. A plugin that refuses Stop stays loaded.
The pose, constraint, input and impact dispatchers deliberately remain resident;
the trike plugin can reload without leaving pointers to freed plugin code.

`TrikePhysics` gathers native contacts and controller input, runs the independent
force solver, commits velocity and updates native wheel/rider caches. Decima
continues to integrate the chassis and handle body collisions. `ScreenAspect`
owns its graphics hooks separately and restores the startup resolution on unload.

The `run` host command supports synchronous developer DLL entry points. Such code
must finish before returning and retain no callbacks. This is a local development
facility with the same process privileges as the game.

## Reload and diagnostics

After a build, `Start-Mod.ps1` attaches the host if needed and reloads the clients.
Use `-BinDirectory` to choose a different build output directory. Select the
running process by `-GameProcessId` if necessary.

```powershell
python tools/client.py GAME_PID status
python tools/client.py GAME_PID call trike status
python tools/client.py GAME_PID call trike "mode 1"
python tools/client.py GAME_PID call trike record
python tools/client.py GAME_PID call trike trace
python tools/client.py GAME_PID reload trike ABSOLUTE_DLL_PATH
```

Replace placeholders with a process ID and DLL path. Reusable diagnostics also
include short `replay` / `replay_pedals` input pulses, `checkpoint` / `reset`,
`tune`, `testspeed`, and input-host `testpad` / `testbuttons` commands. These
commands affect gameplay and are intended for controlled development testing.
The host supports `load NAME DLL`, `unload NAME`, `call NAME COMMAND` and
`run DLL`. Commands and pipe fields are tab-delimited internally.

A new host or dispatcher binary requires a fresh game process. Rebuilding a
resident module does not replace the already loaded copy. Start with a clean game
when checking changes to hooks, shutdown or dispatcher registration.

## Updating bindings

Executable addresses are relative to the image base, not process addresses.
`build_bindings.hpp`, `extra_bindings.hpp` and `pose_bindings.hpp` record the
supported build and entry fingerprints. Some integration functions also carry
local signatures. Verify each function's ABI, object layout and thread/lock
requirements before adding support for another executable. Never bypass a
fingerprint merely to make a new game build load.

## Release pipeline

The build job has read-only repository access. It builds Release, runs every
CTest suite and uploads a verified allowlisted ZIP plus SHA-256 sidecar.
A separate job gets write access only on a `main` push. It creates a draft for
the tested commit, uploads assets and publishes it. Failed builds cannot publish.
Re-running an already published build leaves its release intact; an unfinished
draft can resume. Actions are pinned to reviewed commits.

Version values come from `github.run_number` through `MOD_BUILD_NUMBER`; there
are no version strings to update by hand. Local build number 0 is not a public
release. Keep game data, recordings, logs, personal paths and generated binaries
out of Git.
