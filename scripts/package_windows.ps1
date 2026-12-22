param([string]$Out="dist/CalibStudio-win64")
$ErrorActionPreference="Stop"
if(Test-Path -LiteralPath $Out){throw "Choose an unused folder"}
$bin="build/win-release/bin"
New-Item -ItemType Directory -Path $Out | Out-Null
Copy-Item "$bin/CalibStudio.exe","$bin/calib_cli.exe" $Out
Get-ChildItem "$bin/*.dll" | Where-Object Name -notmatch 'Qt6Test' | Copy-Item -Destination $Out
foreach($folder in 'platforms','styles','imageformats','tls','networkinformation','generic'){
 if(Test-Path "$bin/$folder"){Copy-Item "$bin/$folder" $Out -Recurse}
}
$vs=& "${env:ProgramFiles(x86)}/Microsoft Visual Studio/Installer/vswhere.exe" -latest -products * -property installationPath
$crt=Get-ChildItem "$vs/VC/Redist/MSVC/*/x64/Microsoft.VC143.CRT" -Directory | Select-Object -First 1
if(!$crt){throw "VC143 CRT missing"}
Copy-Item "$($crt.FullName)/*.dll" $Out
foreach($dir in "bridges","bridges/ikalibr","bridges/kalibr","bridges/ros1","bridges/ros2"){
 New-Item -ItemType Directory -Path "$Out/$dir" | Out-Null
 Copy-Item "$bin/$dir/*.py" "$Out/$dir"
}
Copy-Item "$bin/bridges/requirements.txt" "$Out/bridges"
Copy-Item docs/mono/*.md $Out
Copy-Item docs/progress/rig.example.json,docs/progress/target.example.json,docs/progress/checkerboard.example.json,docs/progress/transform.example.json,docs/progress/PROJECTS.md,docs/progress/D01-CHANNELS.md,docs/progress/D02-NOISE.md,docs/progress/D03-CLOUD.md,docs/progress/D04-BRIDGE.md,docs/progress/D05-LAG.md,docs/progress/D06-SPLINE.md,docs/progress/win-release.lock.json $Out
Copy-Item docs/progress/V0*.md $Out
Copy-Item docs/progress/C0*.md $Out
Copy-Item docs/progress/L0*.md $Out
Copy-Item docs/progress/J0*.md $Out
Copy-Item docs/progress/U0*.md $Out
Copy-Item docs/progress/J07-*.json $Out
Copy-Item docs/mono/licenses $Out -Recurse
if($env:VCPKG_ROOT){
 $licenses=Get-Item "$Out/licenses"
 Get-ChildItem "$env:VCPKG_ROOT/installed/x64-windows/share/*/copyright" | Where-Object {$_.Directory.Name -match 'ceres|opencv|eigen|abseil|blas|lapack|ssl|glog|gflags|webp|tiff|jpeg|zlib|png|lzma|sharpyuv|sqlite3'} | ForEach-Object {Copy-Item $_.FullName "$licenses/$($_.Directory.Name).txt"}
}
& "$Out/calib_cli.exe" --help
if($LASTEXITCODE){throw "CLI failed"}
Compress-Archive -LiteralPath $Out -DestinationPath "$Out.zip"

