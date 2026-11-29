# HKG Virtual Around View (`vav-probe` v0.5.0)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 조향 궤적을 합성합니다.

---

## v0.5.0 주요 특징 및 개선사항

- **사전 투영 BEV 메쉬 (`VavMesh`) 기반 고속 GPU 렌더링**:
  - 차량-지면-카메라 역투영(Kannala-Brandt 어안 왜곡 + 외부 파라미터)과 무게 가중치를 `24x28` / `16x20` 비균일 정점 메쉬로 사전 계산해 Mali-400 MP2 프래그먼트 셰이더에서 모든 `atan`/`sqrt`/`exp` 연산을 제거했습니다.
  - 차량 중심(`+0.70 m`) 기준 `512x512` 토로이달 월드 FBO(`14.08 m x 14.08 m`, `0.22 m/cell`)와 경량 후방 라이브 웨지 분리 패스로 GPU 대역폭을 크게 낮췄습니다.
  - `FrameLayout`/`TextView` 반투명 오버드로우를 제거하고 `RGB_565`(`depth=0, stencil=0`) `GLSurfaceView`를 직접 `WindowManager`에 등록하며, HUD 배지는 GL 텍스처(`texSubImage2D`, `250 ms` 주기)로 그립니다.
- **빠른 후방카메라 진입·이탈 전환**:
  - `RearCamera.stopPreview()`/`release()` 훅에 `param.thisObject == activeCamera` 가드를 적용해 이전 세션 인스턴스 GC 파이널라이저가 활성 세션을 조기 종료하던 문제를 수정했습니다.
  - `Camera(0)` 오픈과 EGL/GL 초기화를 병렬 실행(`CAMERA_HW_LOCK` 직렬화)하고, 차종 스프라이트·메쉬를 앱 로드 시 사전 워밍(`prewarmAsync`)하며, `vav_live_gl` 핫 패스에서 동기 진단·로그 덤프 블로킹을 제거했습니다.
- **`D <-> R` 변속 중 분할화면 가림 억제 (`SplitScreenGuard`)**:
  - VAV 활성 중 `com.hkmc.split.manager.SplitScreenManager`를 억제하고 변속 시 재표시 요청 훅 차단 및 상태 감시로 우측 분할화면 미디어/위젯이 어라운드뷰를 덮지 않도록 방지하며, 종료 `200 ms` 후 기존 사용자 설정을 복원합니다.
- **네이티브 NTSC `720x480` 기본 해상도** 및 `3.0s` 무프레임 시 순정 Direct Display 자동 폴백(`auto_fallback`) 지원.

---

## 실차 오프라인 시뮬레이션 결과

기아 니로 EV 실차에서 54.4초간 수집한 주차 세션(`1280x720` 후방 영상 101프레임 + `hscan_mux` 오도메트리)으로 오프라인 BEV 스티칭과 카메라 파라미터 캘리브레이션을 검증한 결과입니다.

### 1. 분할화면 가상 어라운드뷰 (`Smooth Sigmoid`, 54.4초 실차 주차)
![실차 분할화면 가상 어라운드뷰 시뮬레이션](docs/images/03_vav_split_keyframes.jpg)

### 2. 전체 월드 BEV 모자이크 및 HSCAN 폐루프 궤적
- 누적 주행 거리 `16.19 m`, 종점 위치 오차 `0.28 m`, 헤딩 오차 `0.03°`

![전체 월드 BEV 모자이크](docs/images/02_world_mosaic_smooth.jpg)

### 3. 블렌딩 방식 3종 선명도 비교 (`EMA` vs `Hard Sharp` vs `Smooth Sigmoid`)
![블렌딩 3종 비교](docs/images/04_blending_3way_comparison.jpg)

### 4. 카메라 캘리브레이션, PGS 가이드라인/범퍼 마스크 및 단일 프레임 역투영
![캘리브레이션 및 마스크 검증](docs/images/01_calibration_check.jpg)

---

## 모듈 설정 (`vav-probe/settings.json`)

| 키 | 기본값 | 설명 |
|---|---|---|
| `capture_mode` | `vav_live_gl` | 동작 모드 (`vav_live_gl`, `camera_api_replace`, `rearcam_id1_gl`, `telemetry_only`) |
| `layout_mode` | `split_1140_640` | 분할화면 레이아웃 (`1140x720 + 640x720` 좌측 순정 버튼 유지 / `1280x720 + 640x720` 전체화면) |
| `overlay_layer` | `rear_camera` | 윈도우 레이어 (`rear_camera` + `SplitScreenGuard` / `above_split` 2045/2046 시도 후 2035 폴백) |
| `preview_size` | `720x480` | 카메라 해상도 (`720x480`, `640x480`, `1280x720`, `default`) |
| `camera_latency_ms` | `120` | 카메라-CAN 지연 보정 (`0`, `60`, `120`, `200`, `350` ms) |
| `preview_format` | `default` | 픽셀 포맷 (`default` 자동 + NV21 재시도, `nv21`, `yv12`, `yuy2`) |
| `live_rear_wedge` | `true` | 후방 범퍼 직후 라이브 바닥 스트립 합성 |
| `auto_fallback` | `true` | 3.0초 내 프레임 미수신 시 순정 Direct Display 자동 복귀 |
| `show_hud_badge` | `true` | 라이브 FPS / 기어 / 속도 / 조향각 / 누적거리 GL HUD 배지 표시 |
| `enable_hscan` | `true` | `hscan_mux` 실시간 차속·조향각·기어 오도메트리 수신 |

---

## 빌드 방법

Windows PowerShell에서 아래 명령을 실행하면 호스트 단위 테스트(`HostTests`), `d8 --min-api 19` 덱싱, 스텁 미혼입 검증, 패키지 서명 및 배포 ZIP 생성을 일괄 수행합니다.

```powershell
powershell -ExecutionPolicy Bypass -File scripts\package-usb.ps1
```

빌드 산출물 (`out\dist\`):
- `vav-probe-0.5.0-hmgapi-usb.zip` — HMG-API 앱의 **Check USB updates**로 설치
- `vav-probe-0.5.0-nemesis.zip` — NEMESIS USB 자동 설치
- `vav-probe-0.5.0-nemesis-package.zip` — 단일 NEMESIS 패키지 아카이브

---

## 설치 방법

### 방법 A: HMG-API USB 업데이트 (권장)
1. [Releases](https://github.com/GRT47/HKG_headunit_VirtualAroundView/releases)에서 `vav-probe-0.5.0-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다.
   - `USB:\HMGAPI\updates\vav-probe-0.5.0.zip`
   - `USB:\VAV_PROBE\.keep`
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.

### 방법 B: NEMESIS USB 자동 설치
1. `vav-probe-0.5.0-nemesis.zip`을 FAT32/exFAT USB 루트에 압축 해제합니다.
2. 차량 USB 포트에 연결해 NEMESIS 설치를 진행하고, 로그 동기화가 필요하면 USB 루트에 `VAV_PROBE` 폴더를 유지합니다.

---

## PC 오프라인 분석 / 캘리브레이션 도구

진단 녹화 모드(`camera_api_replace` 등)로 수집한 USB의 `VAV_PROBE\session-*` 세션을 PC에서 점검·오프라인 BEV 스티칭 검증할 수 있습니다.

```bash
python tools/inspect_probe.py <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS
python tools/build_vav_demo.py --session <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS --mode smooth
```
