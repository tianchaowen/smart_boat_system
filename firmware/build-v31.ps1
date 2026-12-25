param([string]$Cli="arduino-cli", [string]$Config="$PSScriptRoot/../include", [string]$Library="")
$extra = @()
if ($Library) { $extra = @("--library", $Library) }
foreach ($wifi in 1,0) {
    foreach ($split in 0,1) {
        $flags = "-DV31_SPLIT_EC11=$split -DUSE_WIFI=$wifi"
        if ($wifi) { $flags += " -I`"$(Resolve-Path $Config)`"" }
        Write-Output "USE_WIFI=$wifi V31_SPLIT_EC11=$split"
        & $Cli compile --jobs 5 --fqbn esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi @extra --build-property "compiler.cpp.extra_flags=$flags" "$PSScriptRoot/ship_mcu_controller_v31_dip"
        if ($LASTEXITCODE) { exit $LASTEXITCODE }
    }
}
