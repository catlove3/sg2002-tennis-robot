#!/bin/bash
# Run from WSL with the competition card in the original USB reader.
set -eu
cd "$(dirname "$0")/../../.."
profile=blind
suffix=
flags=()
case ${1:-} in
    --far60) profile=far60; shift ;;
    --field) profile=field$2-fixed; shift 2 ;;
    --cruise55) suffix=-55; flags=("$1"); shift ;;
    --auto55) suffix=-auto55; flags=("$1"); shift ;;
esac
if (( $# )); then
    profile=photo
    python3 work/finals/random/prepare.py "${flags[@]}" "$1"
fi
profile+=$suffix
dir=/mnt/c/Users/USER/AppData/Local/aka00-device/fastboot-20261218/random20-$profile
mkdir -p "$dir"
cp .local/fastboot/ten-random20/"$profile"/{InstallRandom.ps1,random.ext4} "$dir/"
cd "$dir"
/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -NonInteractive -InputFormat None -ExecutionPolicy Bypass -Command '
    $script = Join-Path $PWD "InstallRandom.ps1"
    $p = Start-Process powershell.exe -Verb RunAs -Wait -PassThru -ArgumentList "-NoProfile","-NonInteractive","-ExecutionPolicy","Bypass","-File",$script
    Get-Content -LiteralPath ./install.log
    if ($p.ExitCode -ne 0) { exit $p.ExitCode }
    & ../InstallSingleFinal.ps1 -Action Eject
' < /dev/null
