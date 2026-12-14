$ErrorActionPreference = 'Stop'
$taskScript = Join-Path $PSScriptRoot 'start_demo.sh'
$taskLinuxScript = (& wsl.exe -d Ubuntu --exec wslpath -a $taskScript | Out-String).Trim()
if ($LASTEXITCODE -ne 0 -or -not $taskLinuxScript) {
    throw 'Cannot access Ubuntu WSL. Check the course environment.'
}
& wsl.exe -d Ubuntu --exec bash $taskLinuxScript @args
if ($LASTEXITCODE -ne 0) { throw 'Light Room failed to start.' }
