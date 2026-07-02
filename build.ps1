[CmdletBinding()]
param(
    [switch]$r,

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$BuildArgs
)

$root = $PSScriptRoot
$buildDir = Join-Path -Path $root -ChildPath "build"

function build() {
    if (-Not (Test-Path -Path $buildDir)) {
        rebuild
    } else {
        & cmake --build $buildDir @BuildArgs
    }
}

function rebuild() {
    if (Test-Path -Path $buildDir) {
        Remove-Item -Path $buildDir -Recurse -Force
    }
    & cmake -B $buildDir -S $root -G "Ninja Multi-Config"
    build
}

if ($r) {
    rebuild
} else {
    build
}
