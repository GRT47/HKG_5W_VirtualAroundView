param(
    [string]$SdkVersion = "1.1.0-rc.7"
)

$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
$ModDir = Join-Path $Root "vav-probe"
$TestsDir = Join-Path $Root "tests"
$OutDir = Join-Path $Root "out"
$StubsClassesDir = Join-Path $OutDir "stubs_classes"
$LocalStubsJar = Join-Path $OutDir "stubs.jar"
$ClassesDir = Join-Path $OutDir "classes"
$TestClassesDir = Join-Path $OutDir "test_classes"
$StageRoot = Join-Path $OutDir "stage"
$StageDir = Join-Path $StageRoot "vav-probe"
$PkgDir = Join-Path $OutDir "packages"
$SdkBase = Join-Path $Root ".sdk"
$SdkDir = Join-Path $SdkBase "hmgapi-mod-sdk-$SdkVersion"
$SdkZip = Join-Path $SdkBase "hmgapi-mod-sdk-$SdkVersion.zip"
$LocalDir = Join-Path $Root ".local"
$AuthorKey = Join-Path $LocalDir "author.key"

$SdkCandidates = @(
    $env:ANDROID_HOME,
    $env:ANDROID_SDK_ROOT,
    (Join-Path $env:LOCALAPPDATA "Android\Sdk"),
    "G:\github\android_battery_info\android-sdk"
) | Where-Object { $_ -and (Test-Path $_) }

$AndroidJar = $null
$D8Bat = $null
$DexDump = $null
foreach ($cand in $SdkCandidates) {
    if (!$AndroidJar) {
        $AndroidJar = Get-ChildItem (Join-Path $cand "platforms\android-*\android.jar") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
    if (!$D8Bat) {
        $D8Bat = Get-ChildItem (Join-Path $cand "build-tools\*\d8.bat") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
    if (!$DexDump) {
        $DexDump = Get-ChildItem (Join-Path $cand "build-tools\*\dexdump.exe") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
}
if (!$AndroidJar -or !$D8Bat) {
    throw "Missing android.jar or d8.bat across SDK candidates: $($SdkCandidates -join ', ')"
}
Write-Host "Using android.jar: $AndroidJar"
Write-Host "Using d8.bat:      $D8Bat"

if (!(Test-Path $SdkDir)) {
    New-Item -ItemType Directory -Force -Path $SdkBase | Out-Null
    $LocalSdkCopy = "G:\github\HKG_headunit_theme\.sdk\hmgapi-mod-sdk-$SdkVersion"
    if (Test-Path $LocalSdkCopy) {
        Write-Host "Copying local HMG-API SDK from $LocalSdkCopy ..."
        Copy-Item -Recurse -Force $LocalSdkCopy $SdkDir
    } else {
        if (!(Test-Path $SdkZip)) {
            $url = "https://github.com/Open-HMG/HMG-API/releases/download/v$SdkVersion/hmgapi-mod-sdk-$SdkVersion.zip"
            Write-Host "Downloading $url ..."
            Invoke-WebRequest -Uri $url -OutFile $SdkZip -UseBasicParsing
        }
        Expand-Archive -Path $SdkZip -DestinationPath $SdkDir -Force
    }
}

$RuntimeJar = Join-Path $SdkDir "lib\hmgapi-runtime.jar"
$StubsJar = Join-Path $SdkDir "lib\hmgapi-runtime-stubs.jar"
$EngineJar = Join-Path $SdkDir "lib\hmgapi-engine.jar"

if (!(Test-Path $AuthorKey)) {
    New-Item -ItemType Directory -Force -Path $LocalDir | Out-Null
    & java -cp $EngineJar hmgapi.engine.Signing keygen $AuthorKey
    if ($LASTEXITCODE -ne 0) { throw "Signing keygen failed" }
}

# Normalize shell script line endings to LF and check against unit-commands.txt
$SyncSh = Join-Path $ModDir "bin\sync-probe.sh"
if (Test-Path $SyncSh) {
    $rawSh = [System.IO.File]::ReadAllText($SyncSh)
    $lfSh = $rawSh -replace "`r`n", "`n"
    [System.IO.File]::WriteAllBytes($SyncSh, [System.Text.UTF8Encoding]::new($false).GetBytes($lfSh))

    $forbidden = @('\bfind\b', '\bsed\b', '\bawk\b', '\btr\b', '\bbasename\b', '\bxargs\b', '\bhead\b', '\btail\b', '\bprintf\b', '\bsort\b', '\bcut\b', '\bwc\b')
    foreach ($pat in $forbidden) {
        if ($lfSh -match $pat) {
            throw "sync-probe.sh contains forbidden non-toolbox command matching $pat"
        }
    }
}

# Clean output directories
foreach ($d in @($StubsClassesDir, $ClassesDir, $TestClassesDir, $StageDir)) {
    if (Test-Path $d) { Remove-Item -Recurse -Force $d }
    New-Item -ItemType Directory -Force -Path $d | Out-Null
}
New-Item -ItemType Directory -Force -Path $PkgDir | Out-Null

# 1) Compile compile-only framework stubs -> out\stubs.jar (NEVER passed to d8)
$StubFiles = @(Get-ChildItem -Recurse -Path (Join-Path $ModDir "stubs") -Filter "*.java" | Select-Object -ExpandProperty FullName)
if ($StubFiles.Count -eq 0) { throw "No stub Java files found" }
Write-Host "Compiling compile-only framework stubs..."
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -cp "$AndroidJar" -d $StubsClassesDir @StubFiles
if ($LASTEXITCODE -ne 0) { throw "Stub javac failed" }
if (Test-Path $LocalStubsJar) { Remove-Item -Force $LocalStubsJar }
& jar cf $LocalStubsJar -C $StubsClassesDir .
if ($LASTEXITCODE -ne 0 -or !(Test-Path $LocalStubsJar)) { throw "Failed to create stubs.jar" }

# 2) Compile mod Java sources
$JavaFiles = @(Get-ChildItem -Recurse -Path (Join-Path $ModDir "src") -Filter "*.java" | Select-Object -ExpandProperty FullName)
if ($JavaFiles.Count -eq 0) { throw "No Java files found in vav-probe\src" }
Write-Host "Compiling vav-probe Java sources..."
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -cp "$AndroidJar;$RuntimeJar;$StubsJar;$LocalStubsJar" -d $ClassesDir @JavaFiles
if ($LASTEXITCODE -ne 0) { throw "javac failed" }

# 3) Compile and run host unit tests
$TestFiles = @(Get-ChildItem -Recurse -Path $TestsDir -Filter "*.java" | Select-Object -ExpandProperty FullName)
if ($TestFiles.Count -eq 0) { throw "No test Java files found in tests" }
Write-Host "Compiling & running HostTests..."
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -cp "$ClassesDir" -d $TestClassesDir @TestFiles
if ($LASTEXITCODE -ne 0) { throw "Test javac failed" }
& java -cp "$TestClassesDir;$ClassesDir" dev.hkgvav.probe.HostTests
if ($LASTEXITCODE -ne 0) { throw "HostTests failed" }

# 4) Jar ONLY out\classes (no stubs!) so d8 command line stays short, then dex to hooks.jar
$ClassesJar = Join-Path $OutDir "classes_only.jar"
if (Test-Path $ClassesJar) { Remove-Item -Force $ClassesJar }
& jar cf $ClassesJar -C $ClassesDir .
if ($LASTEXITCODE -ne 0 -or !(Test-Path $ClassesJar)) { throw "Failed to create classes_only.jar" }
$HooksJar = Join-Path $OutDir "hooks.jar"
if (Test-Path $HooksJar) { Remove-Item -Force $HooksJar }
Write-Host "Dexing with d8 (min-api 19)..."
& $D8Bat --release --min-api 19 --lib $AndroidJar --classpath $RuntimeJar --classpath $StubsJar --classpath $LocalStubsJar --output $HooksJar $ClassesJar
if ($LASTEXITCODE -ne 0 -or !(Test-Path $HooksJar)) { throw "d8 failed" }

# Verify compile-only RearCamera stub is NOT defined inside hooks.jar
if ($DexDump) {
    $pyCheck = @'
import zipfile, subprocess, tempfile, os, sys
hj, dd = sys.argv[1], sys.argv[2]
with tempfile.TemporaryDirectory() as td:
    with zipfile.ZipFile(hj) as zf:
        zf.extract('classes.dex', td)
    out = subprocess.check_output([dd, os.path.join(td, 'classes.dex')], text=True, errors='ignore')
    needle = "Class descriptor  : 'Landroid/hardware/RearCamera;'"
    if needle in out:
        sys.exit('ERROR: RearCamera stub leaked into classes.dex!')
    print('Verified: RearCamera stub is NOT defined in hooks.jar/classes.dex')
'@
    $dexCheck = $pyCheck | & python - $HooksJar $DexDump
    if ($LASTEXITCODE -ne 0) { throw "Stub leak check failed: $dexCheck" }
    Write-Host $dexCheck
}

# 5) Stage mod directory
Copy-Item (Join-Path $ModDir "mod.json") $StageDir -Force
Copy-Item (Join-Path $ModDir "settings.json") $StageDir -Force
Copy-Item $HooksJar (Join-Path $StageDir "hooks.jar") -Force
Copy-Item -Recurse (Join-Path $ModDir "bin") (Join-Path $StageDir "bin") -Force

# 6) Sign & verify mod folder
Write-Host "Signing mod package..."
& java -cp $EngineJar hmgapi.engine.Signing sign $StageDir $AuthorKey
if ($LASTEXITCODE -ne 0) { throw "Signing sign failed" }
& java -cp $EngineJar hmgapi.engine.Signing verify $StageDir
if ($LASTEXITCODE -ne 0) { throw "Signing verify failed" }

$ModMeta = Get-Content (Join-Path $ModDir "mod.json") -Raw | ConvertFrom-Json
$ZipOut = Join-Path $PkgDir "$($ModMeta.id)-$($ModMeta.version).zip"
if (Test-Path $ZipOut) { Remove-Item -Force $ZipOut }

# Create POSIX-slash zip
$pyZip = @'
import os, sys, zipfile
src, dst = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(dst, 'w', zipfile.ZIP_DEFLATED) as zf:
    entries = []
    for root, _, files in os.walk(src):
        for fn in files:
            full = os.path.join(root, fn)
            rel = os.path.relpath(full, src).replace(os.sep, '/')
            entries.append((rel, full))
    entries.sort()
    for rel, full in entries:
        assert '\\' not in rel and not rel.startswith('/'), f'bad zip entry: {rel}'
        zf.write(full, rel)
print(f'Packaged {len(entries)} files -> {dst}')
'@
$pyZip | python - $StageDir $ZipOut
if ($LASTEXITCODE -ne 0) { throw "Python zip packaging failed" }
