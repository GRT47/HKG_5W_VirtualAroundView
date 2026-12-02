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
$AppSigningKs = Join-Path $LocalDir "app.p12"
$AppOutDir = Join-Path $OutDir "app"
$DashModelClassesDir = Join-Path $OutDir "dash_model_classes"
$AppApkOut = Join-Path $OutDir "VavDashboard.apk"

$SdkCandidates = @(
    $env:ANDROID_HOME,
    $env:ANDROID_SDK_ROOT,
    (Join-Path $env:LOCALAPPDATA "Android\Sdk"),
    "G:\github\android_battery_info\android-sdk"
) | Where-Object { $_ -and (Test-Path $_) }

$AndroidJar = $null
$D8Bat = $null
$DexDump = $null
$Aapt2 = $null
$ZipAlign = $null
$ApkSigner = $null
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
    if (!$Aapt2) {
        $Aapt2 = Get-ChildItem (Join-Path $cand "build-tools\*\aapt2.exe") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
    if (!$ZipAlign) {
        $ZipAlign = Get-ChildItem (Join-Path $cand "build-tools\*\zipalign.exe") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
    if (!$ApkSigner) {
        $ApkSigner = Get-ChildItem (Join-Path $cand "build-tools\*\apksigner.bat") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName
    }
}
if (!$AndroidJar -or !$D8Bat -or !$Aapt2 -or !$ZipAlign -or !$ApkSigner) {
    throw "Missing Android SDK build tools across candidates: $($SdkCandidates -join ', ')"
}
Write-Host "Using android.jar: $AndroidJar"
Write-Host "Using d8.bat:      $D8Bat"
Write-Host "Using aapt2:       $Aapt2"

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
$ClientJar = Join-Path $SdkDir "lib\hmgapi-client.jar"
$UnitCommands = Join-Path $SdkDir "unit-commands.txt"

if (!(Test-Path $AuthorKey)) {
    New-Item -ItemType Directory -Force -Path $LocalDir | Out-Null
    & java -cp $EngineJar hmgapi.engine.Signing keygen $AuthorKey
    if ($LASTEXITCODE -ne 0) { throw "Signing keygen failed" }
}
if (!(Test-Path $AppSigningKs)) {
    New-Item -ItemType Directory -Force -Path $LocalDir | Out-Null
    $prevErr = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    & keytool -genkeypair -keystore $AppSigningKs -storetype pkcs12 -storepass vavdashboard -keypass vavdashboard -alias vavdashboard -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=HKG Virtual Around View" 2>$null
    $ktExit = $LASTEXITCODE
    $ErrorActionPreference = $prevErr
    if ($ktExit -ne 0 -or !(Test-Path $AppSigningKs)) { throw "App keygen failed ($ktExit)" }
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
    Write-Host "Running HMG-API ScriptCheck on sync-probe.sh..."
    & java -cp $EngineJar hmgapi.engine.ScriptCheck $UnitCommands $SyncSh
    if ($LASTEXITCODE -ne 0) { throw "HMG-API ScriptCheck failed on sync-probe.sh" }
}

# Clean output directories
foreach ($d in @($StubsClassesDir, $ClassesDir, $TestClassesDir, $DashModelClassesDir, $AppOutDir, $StageDir)) {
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

# 3) Compile DashboardModel (pure Java) + HostTests and run host unit tests
$DashModelFile = Join-Path $ModDir "app\java\dev\hkgvav\dashboard\DashboardModel.java"
Write-Host "Compiling DashboardModel + HostTests..."
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -d $DashModelClassesDir $DashModelFile
if ($LASTEXITCODE -ne 0) { throw "DashboardModel javac failed" }
$TestFiles = @(Get-ChildItem -Recurse -Path $TestsDir -Filter "*.java" | Select-Object -ExpandProperty FullName)
if ($TestFiles.Count -eq 0) { throw "No test Java files found in tests" }
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -cp "$ClassesDir;$DashModelClassesDir" -d $TestClassesDir @TestFiles
if ($LASTEXITCODE -ne 0) { throw "Test javac failed" }
& java -cp "$TestClassesDir;$ClassesDir;$DashModelClassesDir" dev.hkgvav.probe.HostTests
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

# 4b) Build & v1-sign bundled Dashboard APK (KitKat API 19)
Write-Host "Building VavDashboard.apk (minSdk/targetSdk 19)..."
$AppSrcRoot = Join-Path $ModDir "app"
$AppResZip = Join-Path $AppOutDir "res.zip"
$AppGenDir = Join-Path $AppOutDir "gen"
$AppBaseApk = Join-Path $AppOutDir "base.apk"
$AppClassesDir = Join-Path $AppOutDir "classes"
$AppClassesJar = Join-Path $AppOutDir "app_classes.jar"
$AppUnsignedApk = Join-Path $AppOutDir "unsigned.apk"
$AppAlignedApk = Join-Path $AppOutDir "aligned.apk"
New-Item -ItemType Directory -Force -Path $AppGenDir, $AppClassesDir | Out-Null

& $Aapt2 compile --dir (Join-Path $AppSrcRoot "res") -o $AppResZip
if ($LASTEXITCODE -ne 0 -or !(Test-Path $AppResZip)) { throw "aapt2 compile failed" }
& $Aapt2 link -I $AndroidJar --manifest (Join-Path $AppSrcRoot "AndroidManifest.xml") --min-sdk-version 19 --target-sdk-version 19 --java $AppGenDir -o $AppBaseApk $AppResZip
if ($LASTEXITCODE -ne 0 -or !(Test-Path $AppBaseApk)) { throw "aapt2 link failed" }

$AppJavaFiles = @()
$AppJavaFiles += @(Get-ChildItem -Recurse -Path (Join-Path $AppSrcRoot "java") -Filter "*.java" | Select-Object -ExpandProperty FullName)
$AppJavaFiles += @(Get-ChildItem -Recurse -Path $AppGenDir -Filter "*.java" | Select-Object -ExpandProperty FullName)
& javac --release 8 -Xlint:-options -Xlint:-deprecation -encoding UTF-8 -cp "$AndroidJar;$ClientJar" -d $AppClassesDir @AppJavaFiles
if ($LASTEXITCODE -ne 0) { throw "Dashboard app javac failed" }

$pyUnpackClient = @'
import zipfile, sys, os
client_jar, out_dir = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(client_jar, 'r') as zf:
    for name in zf.namelist():
        if name.startswith('hmgapi/') and not name.endswith('/'):
            dst = os.path.join(out_dir, name)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with open(dst, 'wb') as f:
                f.write(zf.read(name))
'@
$pyUnpackClient | & python - $ClientJar $AppClassesDir
if ($LASTEXITCODE -ne 0) { throw "Failed to unpack hmgapi-client classes" }

& jar cf $AppClassesJar -C $AppClassesDir .
if ($LASTEXITCODE -ne 0 -or !(Test-Path $AppClassesJar)) { throw "Failed to create app_classes.jar" }
& $D8Bat --release --min-api 19 --lib $AndroidJar --output $AppOutDir $AppClassesJar
if ($LASTEXITCODE -ne 0 -or !(Test-Path (Join-Path $AppOutDir "classes.dex"))) { throw "Dashboard app d8 failed" }

$pyInjectDex = @'
import shutil, zipfile, sys
base_apk, dex_path, unsigned_apk = sys.argv[1], sys.argv[2], sys.argv[3]
shutil.copyfile(base_apk, unsigned_apk)
with zipfile.ZipFile(unsigned_apk, 'a', zipfile.ZIP_DEFLATED) as zf:
    zf.write(dex_path, 'classes.dex')
'@
$pyInjectDex | & python - $AppBaseApk (Join-Path $AppOutDir "classes.dex") $AppUnsignedApk
if ($LASTEXITCODE -ne 0) { throw "Failed to inject classes.dex into unsigned.apk" }

& $ZipAlign -f 4 $AppUnsignedApk $AppAlignedApk
if ($LASTEXITCODE -ne 0 -or !(Test-Path $AppAlignedApk)) { throw "zipalign failed" }

if (Test-Path $AppApkOut) { Remove-Item -Force $AppApkOut }
& $ApkSigner sign --ks $AppSigningKs --ks-pass pass:vavdashboard --min-sdk-version 9 --v2-signing-enabled false --v3-signing-enabled false --out $AppApkOut $AppAlignedApk
if ($LASTEXITCODE -ne 0 -or !(Test-Path $AppApkOut)) { throw "apksigner sign failed" }

& $ApkSigner verify --min-sdk-version 19 --max-sdk-version 19 $AppApkOut
if ($LASTEXITCODE -ne 0) { throw "apksigner verify failed" }

if ($DexDump) {
    $pyApkDexCheck = @'
import zipfile, subprocess, tempfile, os, sys
apk, dd = sys.argv[1], sys.argv[2]
with tempfile.TemporaryDirectory() as td:
    with zipfile.ZipFile(apk) as zf:
        zf.extract('classes.dex', td)
    out = subprocess.check_output([dd, os.path.join(td, 'classes.dex')], text=True, errors='ignore')
    for desc in ("Ldev/hkgvav/dashboard/DashboardActivity;", "Lhmgapi/client/HmgApi;"):
        if desc not in out:
            sys.exit(f"ERROR: Missing expected class {desc} in VavDashboard.apk")
    print("Verified: VavDashboard.apk contains DashboardActivity + HmgApi")
'@
    $apkDexCheck = $pyApkDexCheck | & python - $AppApkOut $DexDump
    if ($LASTEXITCODE -ne 0) { throw "APK dex check failed: $apkDexCheck" }
    Write-Host $apkDexCheck
}

# 5) Stage mod directory (pure mod artifacts + generated icons, zero keys)
Copy-Item (Join-Path $ModDir "mod.json") $StageDir -Force
Copy-Item (Join-Path $ModDir "settings.json") $StageDir -Force
Copy-Item $HooksJar (Join-Path $StageDir "hooks.jar") -Force
Copy-Item $AppApkOut (Join-Path $StageDir "VavDashboard.apk") -Force
Copy-Item -Recurse (Join-Path $ModDir "bin") (Join-Path $StageDir "bin") -Force

& python (Join-Path $Root "scripts\gen_icons.py") $StageDir
if ($LASTEXITCODE -ne 0) { throw "gen_icons.py failed" }
foreach ($ic in @("icon.png", "icon_night.png", "icon_disabled.png", "icon_disabled_night.png")) {
    if (!(Test-Path (Join-Path $StageDir $ic))) { throw "Missing generated icon $ic" }
}
$keyLeaks = Get-ChildItem -Recurse -Path $StageDir -File | Where-Object { $_.Extension -in '.key','.p12','.pfx','.pem','.jks','.keystore' }
if ($keyLeaks) { throw "Key file leaked into StageDir: $($keyLeaks.FullName -join ', ')" }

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
