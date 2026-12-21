[홈 (README)](../README.md) · **설치 · 빌드** · [설정 가이드](settings.md) · [시뮬레이션](simulation.md) · [변경 이력](changelog.md)

---

# 설치 · 빌드 · PC 도구

## 설치 방법

> CN7의 후측방 경고 표시와 자동 종료는 실차 검증 전입니다. 순정 화면을 유지하려면 정차 상태에서 **어라운드뷰 설정 → 동작 모드 → 순정+CAN**을 선택하세요. 모듈을 완전히 해제하려면 HMG-API에서 비활성화하고 변경 사항을 적용하세요.

### 방법 A: HMG-API USB 업데이트 (권장)

1. [Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.24-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다.
   - `USB:\HMGAPI\updates\vav-probe-0.5.24.zip`
   - `USB:\VAV_PROBE\.keep`
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. 적용 후 순정 전체 앱 메뉴 또는 핸들 사용자 버튼(★)에서 **어라운드뷰 설정** 대시보드 앱을 바로 실행할 수 있습니다.

### 방법 B: NEMESIS USB 자동 설치

1. [Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.24-nemesis.zip`을 FAT32/exFAT USB 루트에 압축 해제합니다.
2. 차량 USB 포트에 연결해 NEMESIS 설치를 진행하고, 로그 동기화가 필요하면 USB 루트에 `VAV_PROBE` 폴더를 유지합니다.

---

## CN7 Cal Studio

1. [v0.5.24 소스](https://github.com/GRT47/HKG_5W_VirtualAroundView/archive/refs/tags/v0.5.24.zip)를 풀고 Windows PowerShell에서 프로젝트 루트로 이동합니다. USB의 `VAV_PROBE` 폴더는 PC에 복사해 사용합니다.
2. 아래 명령으로 필요한 패키지를 설치하고 편집기를 엽니다. 웹 브라우저가 자동으로 열리지 않으면 [로컬 편집기](http://127.0.0.1:8765)를 엽니다.

   ```powershell
   python -m pip install numpy pillow scipy av
   python tools/cal_studio.py
   ```

3. **MP4+CAN**을 눌러 `recordings`의 영상과 같은 주행 세션의 `telemetry.csv`, `probe_report.txt`를 선택하고 **페어 불러오기**를 누릅니다. 보고서에 적힌 녹화 파일명이 영상과 같아야 합니다. 보고서를 함께 넣으면 CN7과 G70을 구분하고 실제 녹화 시작 시차를 읽습니다.
4. **Hyundai Avante CN7 (2020)**이 선택됐는지 확인합니다. 주차선이 뚜렷한 시점에서 피치로 좌우 선의 평행도를, 요로 수평선의 기울기를 조절합니다. 한 번에 한 값만 작게 바꾸고 **모자이크 재합성**으로 전진과 후진에서 선이 겹치는지도 비교합니다. 화면 한 장에서 좋아진 값이 다른 시점에도 맞는지 확인합니다.
5. **cal_override.json 저장**을 누릅니다. `profile_id`가 `cn7`인지 확인하고, 기존 파일은 백업한 뒤 USB의 `VAV_PROBE\cal_override.json`에 저장합니다. 차량의 CAN 프로파일은 **자동**을 사용합니다. 이전 `ikpe2` 전용 파일은 `cn7`에 적용되지 않습니다.

## 소스 빌드 방법 (Windows PowerShell)

Windows PowerShell에서 아래 명령을 실행하면 `ScriptCheck`, 호스트 단위 테스트(`HostTests`), `d8 --min-api 19` 덱싱, 스텁 미혼입 검증, `VavDashboard.apk` 빌드·v1 서명, 순정 스타일 런처 아이콘 생성 및 배포 ZIP 생성을 일괄 수행합니다.

```powershell
powershell -ExecutionPolicy Bypass -File scripts\package-usb.ps1
```

### 빌드 산출물 (`out\dist\`)

| 파일명 | 용도 |
|---|---|
| `vav-probe-0.5.24-hmgapi-usb.zip` | HMG-API 앱의 **Check USB updates**로 설치 |
| `vav-probe-0.5.24-nemesis.zip` | NEMESIS USB 자동 설치 |
| `vav-probe-0.5.24-nemesis-package.zip` | 단일 NEMESIS 패키지 아카이브 |

---

## PC 오프라인 분석 / 인터랙티브 캘리브레이션 스튜디오

### 1) PC 웹 캘리브레이션 스튜디오 (`v0.5.17+` 무빌드 USB 보정)

차량 후방카메라 사진(또는 RAW `720x480` `.bin` / USB 세션)을 PC 브라우저 60fps WebGL2에서 직접 보면서 광학 파라미터를 조절하고, 빌드 없이 `cal_override.json` 파일 1개로 차량에 즉시 반영할 수 있습니다.

```bash
python tools/cal_studio.py
# 로컬에 복사해 둔 VAV_PROBE 폴더를 바로 스캔하려면:
python tools/cal_studio.py --vav-root <PATH>\VAV_PROBE
```

1. 브라우저(`http://127.0.0.1:8765/`)에서 아래 중 원하는 방식으로 데이터를 불러옵니다.
   - **`recordings/vav_*.mp4` + CAN 자동 페어링**: `USB:\VAV_PROBE`에 저장된 녹화 `.mp4`와 같은 시각의 `session-*/telemetry.csv`를 자동 매칭해 좌측 카메라(`1280x720`)로 복원하고 **탭 2(실차 CAN 리플레이)**에서 바로 재합성합니다. (브라우저 상단 **`MP4+CAN 직접 열기`**로 임의 폴더 파일 직접 선택 가능)
   - **원본 프레임 세션 (`camera_api_replace`)**: 상단 스캔 목록에서 `f_*.jpg` + `telemetry.csv` 세션을 선택합니다.
   - **단일 이미지/RAW/MP4**: **이미지/RAW/MP4 열기**로 불러온 뒤 영상 시점 스크러버로 원하는 프레임을 선택합니다.
2. 우측 슬라이더(`Pitch`, `Yaw`, `Roll`, `FX/FY/K1/K2`, `CAM_Z/X`, `범퍼 컷`)를 직접 움직이거나 주차선 제어점을 찍고 **Auto-Fit 최적화**를 실행해 `2.50 m` 평행 기준선 및 CAN 궤적과 정렬합니다.
3. 상단 **`cal_override.json 저장`**을 눌러 `USB:\VAV_PROBE\cal_override.json`으로 복사한 뒤 차량에 꽂으면 `sync-probe.sh`가 자동으로 기기에 반영하며, 다음 후진 진입부터 빌드/재설치 없이 즉시 적용됩니다.
4. 기본값으로 되돌리려면 `USB:\VAV_PROBE\cal_override.reset` 빈 파일을 넣고 USB를 연결하면 기기 내 오버라이드 파일이 자동 삭제됩니다.

### 2) 오프라인 CLI 진단 / 데모 빌더

진단 녹화 모드(`camera_api_replace` 등)로 수집한 USB의 `VAV_PROBE\session-*` 세션을 PC에서 점검하고 오프라인 BEV 스티칭을 검증할 수 있습니다.

```bash
python tools/inspect_probe.py <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS
python tools/build_vav_demo.py --session <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS --mode smooth
```
