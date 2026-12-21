param(
    [string]$SdkVersion = "1.1.0-rc.7"
)

$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
$BuildScript = Join-Path $PSScriptRoot "build.ps1"

Write-Host "=== Running build.ps1 ==="
& powershell -ExecutionPolicy Bypass -File $BuildScript -SdkVersion $SdkVersion
if ($LASTEXITCODE -ne 0) { throw "build.ps1 failed" }

$ModDir = Join-Path $Root "vav-probe"
$ModMeta = Get-Content (Join-Path $ModDir "mod.json") -Raw | ConvertFrom-Json
$Id = $ModMeta.id
$Ver = $ModMeta.version

$PkgZip = Join-Path $Root "out\packages\$Id-$Ver.zip"
$SdkDir = Join-Path $Root ".sdk\hmgapi-mod-sdk-$SdkVersion"
$EngineJar = Join-Path $SdkDir "lib\hmgapi-engine.jar"
$DistDir = Join-Path $Root "out\dist"
New-Item -ItemType Directory -Force -Path $DistDir | Out-Null

$env:HMG_ROOT = $Root
$env:HMG_SDK_DIR = $SdkDir
$env:HMG_MOD_DIR = $ModDir
$env:HMG_PKG_ZIP = $PkgZip
$env:HMG_DIST_DIR = $DistDir
$env:HMG_ENGINE_JAR = $EngineJar

$pyPkg = @'
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile

sdk_dir = os.environ["HMG_SDK_DIR"]
mod_dir = os.environ["HMG_MOD_DIR"]
pkg_zip = os.environ["HMG_PKG_ZIP"]
dist_dir = os.environ["HMG_DIST_DIR"]
engine_jar = os.environ["HMG_ENGINE_JAR"]

with zipfile.ZipFile(pkg_zip, "r") as zf:
    names = zf.namelist()
    assert "mod.json" in names, "mod.json missing at top of signed package"
    assert "META-HMGAPI/signature" in names, "META-HMGAPI/signature missing in signed package"
    mod_json_bytes = zf.read("mod.json")

m = json.loads(mod_json_bytes.decode("utf-8"))
mid, ver = m["id"], m["version"]
if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,63}", mid) or mid == "hmgapi":
    sys.exit(f"bad mod id {mid!r}")
pkg_id = "hmgapi." + mid
if len(pkg_id) > 64:
    sys.exit(f"NEMESIS package id too long: {pkg_id}")

def text(s, n):
    s = " ".join(str(s).replace('"', "'").split())
    return s if len(s) <= n else s[:n - 3].rstrip() + "..."

name = text(m.get("name") or mid, 64)
short_desc = text("HMG-API mod: " + name, 64)
detail_desc = text(f"{name} {ver}, a HMG-API mod (needs HMG-API). {m.get('description', '')}", 256)

def one(v):
    v = v if isinstance(v, list) else [v] if v is not None else ["*"]
    v = [str(x) for x in v]
    if any(x.startswith("!") or not re.fullmatch(r"[A-Za-z0-9_]+", x) or x == "all" for x in v):
        return ["*"]
    return v

sysv = m.get("system")
sysv = [] if sysv in (None, "all", "*") else sysv if isinstance(sysv, list) else [sysv]
ents = []
for s in sysv:
    if not isinstance(s, dict):
        ents = []
        break
    prod = s.get("product")
    if prod is not None and "model" not in s:
        prod = [str(x) for x in (prod if isinstance(prod, list) else [prod])]
        globs = ["*.*.*.*"] if any(x.startswith("!") or x in ("all", "*") for x in prod) else [x + "*" for x in prod]
    else:
        globs = [(mo, r, f) for mo in one(s.get("model")) for r in one(s.get("region")) for f in one(s.get("firmware"))]
    for g in globs:
        if g not in ents:
            ents.append(g)

def osjoin(es):
    out = []
    for e in es:
        g = e if isinstance(e, str) else "%s.%s.*.%s" % e
        if g not in out:
            out.append(g)
    return "any" if not out or "*.*.*.*" in out else ",".join(out)

os_val = osjoin(ents)

nv_py = os.path.join(sdk_dir, "bin", "nemesis-version.py")
nm_py = os.path.join(sdk_dir, "bin", "nemesis-meta.py")
mod_json_path = os.path.join(mod_dir, "mod.json")

pkg_ver = subprocess.check_output([sys.executable, nv_py, ver], text=True).strip()
depends = subprocess.check_output([sys.executable, "-X", "utf8", nm_py, "depends", pkg_id, "hmgapi@>=1.0", "--mod", mod_json_path], text=True).strip()

vars_map = {
    "ID": mid,
    "VERSION": ver,
    "PACKAGE_ID": pkg_id,
    "PACKAGE_VERSION": pkg_ver,
    "NAME": name,
    "SHORT_DESC": short_desc,
    "DETAILED_DESC": detail_desc,
    "OS": os_val,
    "DEPENDS": depends,
}

def render_template(path):
    txt = open(path, "r", encoding="utf-8").read().replace("\r\n", "\n")
    for k, v in vars_map.items():
        txt = txt.replace(f"@{k}@", v)
    leftover = re.findall(r"@[A-Z0-9_]+@", txt)
    assert not leftover, f"Unresolved template placeholders in {path}: {leftover}"
    return txt.encode("utf-8")

def read_lf(path):
    raw = open(path, "rb").read().replace(b"\r\n", b"\n")
    assert b"\r" not in raw, f"CR found in {path}"
    return raw

nemesis_dir = os.path.join(sdk_dir, "nemesis")
nemesis_data_pkg = render_template(os.path.join(nemesis_dir, "mod", "NEMESIS.data.in"))
readme_stick = render_template(os.path.join(nemesis_dir, "mod", "README.txt"))
preinstall_sh = read_lf(os.path.join(nemesis_dir, "mod", "scripts", "preinstall.sh"))
postinstall_sh = read_lf(os.path.join(nemesis_dir, "mod", "scripts", "postinstall.sh"))
preuninstall_sh = read_lf(os.path.join(nemesis_dir, "mod", "scripts", "preuninstall.sh"))
open_sh = read_lf(os.path.join(nemesis_dir, "bin", "open.sh"))
pkg_bytes = open(pkg_zip, "rb").read()
mod_id_bytes = (mid + "\n").encode("utf-8")

def write_unix_zip(out_path, items):
    with zipfile.ZipFile(out_path, "w") as zf:
        for arc_path, data_bytes, mode in sorted(items, key=lambda x: x[0]):
            assert "\\" not in arc_path and not arc_path.startswith("/"), f"bad zip path: {arc_path}"
            zi = zipfile.ZipInfo(arc_path, date_time=(2026, 1, 1, 0, 0, 0))
            zi.create_system = 3  # Unix
            zi.external_attr = (mode & 0xFFFF) << 16
            zi.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(zi, data_bytes)

# 1) <id>-<ver>-nemesis-package.zip
nemesis_pkg_zip = os.path.join(dist_dir, f"{mid}-{ver}-nemesis-package.zip")
write_unix_zip(nemesis_pkg_zip, [
    ("NEMESIS.data", nemesis_data_pkg, 0o100644),
    ("bin/open.sh", open_sh, 0o100755),
    ("mod/id", mod_id_bytes, 0o100644),
    ("mod/package.zip", pkg_bytes, 0o100644),
    ("scripts/postinstall.sh", postinstall_sh, 0o100755),
    ("scripts/preinstall.sh", preinstall_sh, 0o100755),
    ("scripts/preuninstall.sh", preuninstall_sh, 0o100755),
])

# 2) <id>-<ver>-nemesis.zip (USB stick root for NEMESIS auto-install)
nemesis_stick_data = (f"[nemesis]\nversion=1.0\ntype=install\npath=packages/{pkg_id}.zip\n").encode("utf-8")
nemesis_pkg_bytes = open(nemesis_pkg_zip, "rb").read()
nemesis_usb_zip = os.path.join(dist_dir, f"{mid}-{ver}-nemesis.zip")
write_unix_zip(nemesis_usb_zip, [
    ("NEMESIS.data", nemesis_stick_data, 0o100644),
    ("README.txt", readme_stick, 0o100644),
    (f"packages/{pkg_id}.zip", nemesis_pkg_bytes, 0o100644),
])

# 3) <id>-<ver>-hmgapi-usb.zip (USB stick root for HMG-API app Check USB updates)
readme_usb = (
    "HKG Virtual Around View " + ver + " - USB 설치 및 실차 테스트 안내\n"
    "===============================================================\n\n"
    "[설치 방법 A - HMG-API 앱 사용 (권장)]\n"
    "1. 이 ZIP 파일의 내용을 FAT32 또는 exFAT USB 드라이브 최상위(루트)에 압축 해제합니다.\n"
    "   -> USB:/HMGAPI/updates/" + mid + "-" + ver + ".zip\n"
    "   -> USB:/VAV_PROBE/.keep\n"
    "2. 차량에 USB를 꽂고 헤드유닛에서 HMG-API 앱을 실행합니다.\n"
    "3. 'Check USB updates' -> " + mid + " 설치 후 반드시 'Apply changes'를 누릅니다.\n\n"
    "[설치 방법 B - NEMESIS 자동 설치]\n"
    "1. " + mid + "-" + ver + "-nemesis.zip을 USB 루트에 압축 해제해 설치합니다.\n"
    "2. 기존 버전(v0.2.0)이 설치되어 있었다면 설치 완료 후 헤드유닛 재부팅 또는\n"
    "   HMG-API 앱에서 'Apply changes'를 한 번 눌러 새 hooks.jar를 반영합니다.\n\n"
    "[실차 동작 확인]\n"
    "1. 기본 모드(vav_live_gl): R단 변속 시 좌측 1140x720 라이브 후방카메라 +\n"
    "   우측 640x720 실시간 Virtual Around View 탑뷰가 즉시 표시됩니다.\n"
    "   CN7에서는 순정 창 구조가 호환될 때만 VAV를 표시합니다. 경고 표시와 자동 종료는 실차 확인 전입니다.\n"
    "   순정 화면이 필요하면 동작 모드에서 '순정+CAN'을 선택하세요.\n"
    "2. 전체 앱 메뉴 또는 핸들 사용자 버튼(★)에서 '어라운드뷰 설정' 앱을 열면\n"
    "   재부팅 없이 조향비·요 트림·녹화·콜드부팅·준비완료 알림 등 27개 설정을 즉시 제어할 수 있습니다.\n"
    "3. 만약 3초 이내 프레임이 0개이면 자동으로 순정 후방카메라 화면으로 안전 복구되며,\n"
    "   세션 종료 시 진단 로그가 USB:/VAV_PROBE/에 자동 저장됩니다.\n"
).encode("utf-8")

hmgapi_usb_zip = os.path.join(dist_dir, f"{mid}-{ver}-hmgapi-usb.zip")
write_unix_zip(hmgapi_usb_zip, [
    (f"HMGAPI/updates/{mid}-{ver}.zip", pkg_bytes, 0o100644),
    ("VAV_PROBE/.keep", b"vav-probe\n", 0o100644),
    ("README-USB.txt", readme_usb, 0o100644),
])

for zp in (nemesis_pkg_zip, nemesis_usb_zip, hmgapi_usb_zip):
    with zipfile.ZipFile(zp, "r") as zf:
        print(f"\n=== {os.path.basename(zp)} ({os.path.getsize(zp)} bytes) ===")
        for zi in zf.infolist():
            assert "\\" not in zi.filename and not zi.filename.startswith("/")
            assert zi.create_system == 3
            mode = (zi.external_attr >> 16) & 0o7777
            if zi.filename.endswith(".sh"):
                assert mode == 0o755, f"{zi.filename} mode {oct(mode)} != 0755"
                assert b"\r" not in zf.read(zi.filename), f"CR in {zi.filename}"
            if zi.filename in ("NEMESIS.data", "README.txt", "mod/id"):
                raw = zf.read(zi.filename)
                assert b"\r" not in raw, f"CR in {zi.filename}"
                assert not re.search(rb"@[A-Z0-9_]+@", raw), f"placeholder in {zi.filename}"
            print(f"  {oct(mode)}  {zi.file_size:8d}  {zi.filename}")

print("\n=== Inner NEMESIS.data ===")
print(nemesis_data_pkg.decode("utf-8").rstrip())
print("\n=== Stick NEMESIS.data ===")
print(nemesis_stick_data.decode("utf-8").rstrip())

tmp_dir = tempfile.mkdtemp(prefix="vavprobe_verify_")
try:
    with zipfile.ZipFile(nemesis_pkg_zip, "r") as zf:
        inner_path = os.path.join(tmp_dir, "inner.zip")
        with open(inner_path, "wb") as f:
            f.write(zf.read("mod/package.zip"))
    mod_unpack = os.path.join(tmp_dir, "mod")
    with zipfile.ZipFile(inner_path, "r") as zf:
        zf.extractall(mod_unpack)
    res = subprocess.run(["java", "-cp", engine_jar, "hmgapi.engine.Signing", "verify", mod_unpack],
                         capture_output=True, text=True, check=True)
    print("\n=== Inner signed package verification ===")
    print(res.stdout.strip())
finally:
    shutil.rmtree(tmp_dir, ignore_errors=True)
'@

$previousOutputEncoding = $OutputEncoding
try {
    $OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    $pyPkg | python -X utf8 -
} finally {
    $OutputEncoding = $previousOutputEncoding
}
if ($LASTEXITCODE -ne 0) { throw "USB packaging failed" }
