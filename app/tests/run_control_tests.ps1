param(
    [string]$Compiler = "C:/msys64/ucrt64/bin/g++.exe",
    [string]$CompileDatabase = "",
    [ValidateSet("all", "control", "input", "remote")]
    [string]$Suite = "all",
    [switch]$KeyboardControl
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repo = (Resolve-Path (Join-Path $PSScriptRoot "../..")).Path
if ([string]::IsNullOrEmpty($CompileDatabase))
{
    $CompileDatabase = Join-Path $repo "build/h723_mc02/compile_commands.json"
}
if (-not (Test-Path -LiteralPath $CompileDatabase))
{
    throw "A configured firmware compile_commands.json is required; pass -CompileDatabase."
}
if (-not (Get-Command $Compiler -ErrorAction SilentlyContinue))
{
    throw "Host g++ was not found; pass -Compiler with its path."
}

$database = Get-Content -LiteralPath $CompileDatabase -Raw | ConvertFrom-Json
$entry = $database | Where-Object {
    $_.file -match '[\\/]app[\\/]robot[\\/]control[\\/]control\.cpp$'
} | Select-Object -First 1
if ($null -eq $entry)
{
    throw "The compilation database has no app/robot/control/control.cpp entry."
}

# Reuse the firmware's real type headers and definitions, without ARM compiler options.
$flags = @()
$tokens = [regex]::Matches($entry.command, '(?:[^\s"]+|"[^"]*")+')
for ($i = 0; $i -lt $tokens.Count; ++$i)
{
    $token = $tokens[$i].Value.Replace('"', '')
    if ($token -eq "-I" -or $token -eq "-D")
    {
        ++$i
        $flags += $token + $tokens[$i].Value.Replace('"', '')
    }
    elseif ($token.StartsWith("-I") -or $token.StartsWith("-D"))
    {
        $flags += $token
    }
}
if ($KeyboardControl)
{
    $flags += "-DKEYBOARD_CONTROL=1"
}

$build = Join-Path $repo "build/control-tests"
New-Item -ItemType Directory -Path $build -Force | Out-Null
$controlSources = @("control", "remote", "axis", "gimbal", "shooter", "chassis") | ForEach-Object {
    Join-Path $repo "app/robot/control/$_.cpp"
}
$suites = @($Suite)
if ($Suite -eq "all")
{
    $suites = @("control", "input", "remote")
}

Push-Location $entry.directory
try
{
    foreach ($name in $suites)
    {
        $executable = Join-Path $build "$($name)_test.exe"
        $sources = @()
        if ($name -ne "remote")
        {
            $sources += $controlSources
            $sources += Join-Path $repo "app/robot/Service/ServiceVision.cpp"
            $sources += Join-Path $PSScriptRoot "$($name)_test.cpp"
        }
        else
        {
            $sources += Join-Path $PSScriptRoot "remote_receiver_test.cpp"
        }
        if ($name -eq "input")
        {
            $sources += Join-Path $repo "app/robot/Task/TaskInput.cpp"
        }
        elseif ($name -eq "control")
        {
            $sources += Join-Path $PSScriptRoot "stubs/vision_runtime.cpp"
        }
        if ($name -ne "control")
        {
            $sources += Join-Path $repo "devices/remoter/remoter/src/remoter.cpp"
            $sources += Join-Path $repo "devices/remoter/vt03/src/vt03.cpp"
            $sources += Join-Path $PSScriptRoot "stubs/remote_uart.cpp"
        }
        $arguments = @("-std=c++17", "-O0", "-g", "-Wall", "-Wextra", "-Werror", "-static",
            "-I" + (Join-Path $PSScriptRoot "stubs")) +
            $flags + $sources + @("-o", $executable)
        & $Compiler @arguments
        if ($LASTEXITCODE -ne 0)
        {
            throw "$name test compilation failed with exit code $LASTEXITCODE."
        }
        & $executable
        if ($LASTEXITCODE -ne 0)
        {
            throw "$name tests failed with exit code $LASTEXITCODE."
        }
    }
}
finally
{
    Pop-Location
}
