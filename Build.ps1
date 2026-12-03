param(
    [ValidatePattern('^\d+$')][string]$BuildNumber = '0',
    [ValidateSet('Debug', 'Release')][string]$Configuration = 'Release',
    [switch]$Package
)
$ErrorActionPreference = 'Stop'
$build = Join-Path $PSScriptRoot 'build'
& cmake -S $PSScriptRoot -B $build -A x64 "-DMOD_BUILD_NUMBER=$BuildNumber"
if ($LASTEXITCODE -ne 0) { throw 'CMake configuration failed' }
& cmake --build $build --config $Configuration --parallel
if ($LASTEXITCODE -ne 0) { throw 'Compilation failed' }
& ctest --test-dir $build -C $Configuration --output-on-failure
if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
if ($Package) {
    & python (Join-Path $PSScriptRoot 'tools/package.py') --build-dir $build --config $Configuration --version $BuildNumber
    if ($LASTEXITCODE -ne 0) { throw 'Packaging failed' }
}
