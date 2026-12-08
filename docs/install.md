[홈 (README)](../README.md) · **설치 · 빌드** · [설정 가이드](settings.md) · [시뮬레이션](simulation.md) · [변경 이력](changelog.md)

---

# 설치 · 빌드 · PC 도구

## 설치 방법

### 방법 A: HMG-API USB 업데이트 (권장)

1. [Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.15-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다.
   - `USB:\HMGAPI\updates\vav-probe-0.5.15.zip`
   - `USB:\VAV_PROBE\.keep`
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. 적용 후 순정 전체 앱 메뉴 또는 핸들 사용자 버튼(★)에서 **어라운드뷰 설정** 대시보드 앱을 바로 실행할 수 있습니다.

### 방법 B: NEMESIS USB 자동 설치

1. [Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.15-nemesis.zip`을 FAT32/exFAT USB 루트에 압축 해제합니다.
2. 차량 USB 포트에 연결해 NEMESIS 설치를 진행하고, 로그 동기화가 필요하면 USB 루트에 `VAV_PROBE` 폴더를 유지합니다.

---

## 소스 빌드 방법 (Windows PowerShell)

Windows PowerShell에서 아래 명령을 실행하면 `ScriptCheck`, 호스트 단위 테스트(`HostTests`), `d8 --min-api 19` 덱싱, 스텁 미혼입 검증, `VavDashboard.apk` 빌드·v1 서명, 순정 스타일 런처 아이콘 생성 및 배포 ZIP 생성을 일괄 수행합니다.

```powershell
powershell -ExecutionPolicy Bypass -File scripts\package-usb.ps1
```

### 빌드 산출물 (`out\dist\`)

| 파일명 | 용도 |
|---|---|
| `vav-probe-0.5.15-hmgapi-usb.zip` | HMG-API 앱의 **Check USB updates**로 설치 |
| `vav-probe-0.5.15-nemesis.zip` | NEMESIS USB 자동 설치 |
| `vav-probe-0.5.15-nemesis-package.zip` | 단일 NEMESIS 패키지 아카이브 |

---

## PC 오프라인 분석 / 캘리브레이션 도구

진단 녹화 모드(`camera_api_replace` 등)로 수집한 USB의 `VAV_PROBE\session-*` 세션을 PC에서 점검하고 오프라인 BEV 스티칭을 검증할 수 있습니다.

```bash
python tools/inspect_probe.py <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS
python tools/build_vav_demo.py --session <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS --mode smooth
```
