param([int]$GameProcessId = 0, [switch]$NoAspect, [string]$BinDirectory)
$ErrorActionPreference = 'Stop'
if (-not $GameProcessId) {
    $games = @(Get-Process -Name ds -ErrorAction Stop)
    if ($games.Count -ne 1) { throw 'Specify -GameProcessId when more than one game process exists.' }
    $GameProcessId = $games[0].Id
}
if (-not $BinDirectory) {
    $BinDirectory = Join-Path $PSScriptRoot 'bin'
    if (-not (Test-Path -LiteralPath $BinDirectory)) { $BinDirectory = Join-Path $PSScriptRoot 'build/bin/Release' }
}
$BinDirectory = (Resolve-Path -LiteralPath $BinDirectory).Path
$client = Join-Path $PSScriptRoot 'tools/client.py'
function Invoke-ModClient {
    param([Parameter(ValueFromRemainingArguments=$true)][string[]]$Arguments)
    & python $client $GameProcessId @Arguments
    if ($LASTEXITCODE -ne 0) { throw "Mod command failed: $($Arguments[0])" }
}
Invoke-ModClient preflight
& python $client $GameProcessId check
if ($LASTEXITCODE -ne 0) {
    Invoke-ModClient attach (Join-Path $BinDirectory 'DSDevHost.dll')
    Start-Sleep -Milliseconds 250
}
$status = (Invoke-ModClient status) -join "`n"
$dependencies = [ordered]@{
    posehost = 'DSDevPoseHost.dll'
    constraintv2 = 'DSDevConstraintHost.dll'
    inputv2 = 'DSDevInputHost.dll'
    impacthost = 'DSDevImpactHost.dll'
}
foreach ($entry in $dependencies.GetEnumerator()) {
    if ($status -notmatch "(?m)^$($entry.Key) ") {
        Invoke-ModClient load $entry.Key (Join-Path $BinDirectory $entry.Value)
    }
}
Invoke-ModClient reload trike (Join-Path $BinDirectory 'TrikePhysics.dll')
if (-not $NoAspect) { Invoke-ModClient reload screenaspect (Join-Path $BinDirectory 'ScreenAspect.dll') }
Write-Host 'Ready. F10: Stock / Improved / Fun. Triggers accelerate/brake; left stick steers; either stick Y controls pitch.'
