# Improved Trike Physics

A Windows x64 mod for Death Stranding Director's Cut, with an independent
screen-aspect plugin and a reloadable development host. Author: jakzo.

The replacement trike solver adds suspension response, traction-limited drive,
stronger service brakes, finite parking brakes, rider weight shift and airborne
pitch control. It balances roll against gravity on side slopes. Wheel-only
suspension jolts no longer request native hard-impact rider feedback; body
collision handling remains active.

## Compatibility

The native bindings target the Xbox/Microsoft Store Director's Cut executable
with PE timestamp `0x698aa5db` and image size `0x086e0000`. Hook fingerprints
must match. Other storefronts and executable updates need new verified bindings.
No game executable, assets, saves or reverse-engineering dumps are distributed.
This is experimental software; the automated simulations do not cover every
terrain, cargo or native cutscene combination.

## Run

1. Download a numbered release and extract the entire ZIP into its own folder.
2. Install 64-bit Python 3.10 or newer and launch the supported game normally.
3. Load a save, then run `Start-Mod.cmd`. Use the same elevation level as the game.

F10 cycles **Stock**, **Improved** and **Fun**. RT accelerates; LT brakes and
then reverses after stopping. Left stick steers. Either stick's vertical axis
controls pitch, with right-stick priority. Grounded pitch has a 25% deadzone.
Fun uses larger virtual tires, twice the speed limits and stronger pitch control.

The screen plugin follows the game window's aspect ratio and fits menus/HUD to
a centered 16:9 canvas on taller displays. To omit it:

```powershell
./Start-Mod.ps1 -NoAspect
```

The host and small native dispatchers stay loaded until game exit. Stock restores
native trike handling. Restarting the game removes the runtime hooks; no game files
are installed or patched on disk. Do not combine this with an older experimental
`avrt.dll` proxy or another mod hooking the same vehicle functions. The launcher
checks for the old game-local proxy before attaching. If it is already loaded,
disable it in the game folder and restart the game, then run the launcher again.

## Build

Requires CMake 3.24+, Visual Studio 2022 or newer with the C++ desktop workload
and a Windows SDK, plus 64-bit Python for the tools.

```powershell
./Build.ps1 -BuildNumber 0 -Package
```

The script builds the DLLs, runs CTest and creates `dist/ImprovedTrikePhysics-0.zip`.
Build `0` is for local development. The release ZIP contains only the seven
runtime DLLs, launcher, client, license notices, version and integrity manifest.
Tests and source stay in the repository.

## Repository

- `src/physics/`: solver, native-memory bridge, tuning and executable bindings.
- `src/runtime/`: plugin host, controller integration, pose/input/impact dispatchers
  and independent aspect plugin.
- `tests/`: domain regression tests and shared simulation fixtures.
- `tools/`: host client, release packager and source privacy audit.
- `third_party/minhook/`: required hook-library source and its BSD license.

See [development documentation](docs/DEVELOPMENT.md) for reload commands,
architecture and test coverage.

## Releases

GitHub Actions builds and tests pull requests. Every push to `main`, including a
merged pull request, builds and publishes a release after all checks pass.
The workflow's numeric run number is the version, release tag, DLL file/product
version and ZIP suffix. A rerun retains the same version. Manual workflow runs
validate and package the project without publishing a release.

Project code is MIT licensed. MinHook's license is included separately.
