# HKG Virtual Around View (`vav-probe` v0.5.9)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 조향 궤적을 합성합니다.

---

## v0.5.9 (어라운드뷰 화질·방향 보정)

- **주행 중 `D <-> R` 변속 반대 방향 스크롤 고착 해소 (`OdometryTracker`)**:
  - 기존 `prevVKph <= 0.40 kph` 상한 조건을 제거하고, 완전 정차(`<= 0.18 kph`), 속도 저점 반등(속도 상한 없음), `0.35 kph` 이하 저속 반전 정체(`>= 220 ms`), `1,800 ms` 안전 타임아웃을 결합해 `0.5 kph` 등 높은 최저속도 변속에서도 진행 부호가 즉시 전환됩니다.
- **`1024x1024` + `GL_DEPTH_COMPONENT16` 화질 보호 FBO (`VavMesh` + `VavGlRenderer`)**:
  - 월드 FBO 해상도를 `512x512` -> `1024x1024` (`72.7 px/m`)로 4배 확대하고, 정점별 화질 깊이(`qDepth`, `dBeh=0.58 m` 부근 최적) 기반 하드웨어 깊이 테스트로 근거리 선명 픽셀이 원거리 흐린 프레임·3D 차체에 덮이지 않도록 보호합니다.
  - 퓨즈 범위(`dBeh 0.16~2.05 m`, `|y| <= 1.95 m`)와 직후방 라이브 웨지(`0.16~0.85 m`, `alpha=0.82`)를 다듬어 이중상 잔상과 외곽 3D 번짐을 줄이고, `SurfaceTexture.getTimestamp()` 기반 포즈 매칭 + `camera_latency_ms` 기본값을 `60 ms`로 조정했습니다.
- **2단계 가이드라인 마스킹**:
  - 빨강·파랑 가이드라인 및 테두리는 타이트 스텝으로 무조건 제거하고, 노랑만 넓은 스텝(`2.2x`)으로 블록 판별(`ySolid`)을 수행해 `~10 px` 노란 가이드라인은 지우되 **`~45 px` 노란 스토퍼·주황 바닥 마킹은 보존**합니다.

---

## v0.5.4 ~ v0.5.8 주요 변경사항 (P2 30fps 안정화 + P3 고속 진입 + 실험적 녹화)

- **v0.5.4 (P2 30fps 단일 패리티 및 미세 버벅임 제거)**:
  - `FramePacer` 30fps 단일 필드 패리티 고정 + 매 프레임 `updateTexImage()` 즉시 drain (`BufferQueue` 정체 방지)
  - `SurfaceTexture` 콜백 전용 `HandlerThread("vav-st-cb")` 오프로드, `CanSignals.snapshotInto()` 핫패스 무할당, `MIN_FUSE_INTERVAL_MS=60`, `GLSurfaceView` -> `SurfaceView` + FBO `glClear` 최적화
  - 실차 검증(`v0.5.2` -> `v0.5.4`): `st_ts_dt` `b20_40` `26.0% -> 96.4%` (`b10_20 0%`), `draw_nonfuse` p50 `11.91 -> 3.19 ms`, `draw_fuse` p50 `13.26 -> 3.64 ms`, `SurfaceFlinger queued-frames=3 -> 0`, 커널 `SKIPPED FRAME=0`, `GC_FOR_ALLOC=0`
- **v0.5.5 ~ v0.5.6 (P3 초고속 진입 & `YUY2` 포맷 확정)**:
  - `VavGlEngine`: 영속 `EGL14` 컨텍스트·셰이더·월드 FBO를 부팅 시 사전 워밍(`354 ms`)하고 매 세션 재사용(`13~14 ms`)
  - `gear_r_preopen` + `ty=2045` 오버레이: `VCU1 gear=7` 감지 즉시 선행 오픈 후 순정 `RearCamera.open()` 무중단 인계 -> 실차 **`gearR -> firstRender = 652 ms`** (순정 `open() 1,259 ms`보다 `-607 ms` 빠름)
  - `tcc_cam` WDMA 실차 검증에 따라 `YUY2` 포맷 고정(재시도도 `YUY2` 전용; `NV21`/`YV12`는 진단 전용)
- **v0.5.7 ~ v0.5.8 (토글형 USB 녹화 — 실험적)**:
  - `record_video` 토글(기본 `false`), `RecordingPolicy`, `VavVideoRecorder`, `sync-probe.sh` `recordings/*.mp4` USB 이동 추가
  - **알려진 제한**: Gen5W Android 4.4.2 `OMX.google.h264.encoder` `encodeLoop()` `IllegalStateException` 수정 전이므로 현재 실험 기능이며 일상 주행에서는 기본값 `false` 유지를 권장합니다.

---

## v0.5.1 ~ v0.5.2 주요 변경사항 (P0 안정화 + P1 실차 계측)

- **v0.5.1 (P0 안정화·안전성·USB I/O 경량화)**:
  - `VavLiveGlBridge.stop()` 종료 순서를 재정렬(즉시 `View.INVISIBLE` -> `Camera.stopPreview()/release()` 선행 -> `onPause()`/`SurfaceTexture.release()`/`removeViewImmediate()`)하고 `awaitCameraClosed(1500)` 동기화 + 1회 재시도로 `cam.release()` 행 및 순정 복귀 레이스를 차단했습니다.
  - `RearCamera.Parameters` 캐시(`cachedStockParams`)로 폴백 시 `getParameters()` 실패를 방지하고, 기본 `capture_mode`를 `vav_live_gl`로 통일했습니다.
  - `BootLogger` 비동기 큐(용량 512, `UncaughtExceptionHandler` 크래시 flush)와 밀리초·시퀀스 세션 디렉터리명(`-SSS-NNN`)을 적용했습니다.
  - `debug_logging`(기본 `false`, 세션 CSV/리포트/USB 동기화 토글) 및 `force_fallback_test`(기본 `false`, 1.0초 후 순정 폴백 강제 검증) 설정을 추가했습니다.
  - `sync-probe.sh`: `renice 19` + `ionice idle`, `.camera_active` PID 감시 중 USB 복사 유예, `hmgapid usb` `/VAV_PROBE` 경로 정규화, 변경 감지 복사 적용 및 5초 heartbeat 복사를 제거했습니다.
- **v0.5.2 (P1 실차 성능·지연 계측)**:
  - `PerfMetrics` (핫 패스 제로 할당): 프레임 도착/렌더/드롭 카운트, `onDrawFrame` fuse vs non-fuse 시간 및 렌더 간격 p50/p95/p99를 계측합니다.
  - `SurfaceTexture.getTimestamp()` 클럭 도메인 및 프레임 간격 버킷(`10-20ms` vs `20-40ms`)을 계측합니다.
  - 상시 `sharedHscan` 기반 `VCU1 gear=7` -> `RearCamera.open` -> `Camera.open` -> 첫 프레임 -> `onDrawFrame` 진입 타임라인을 계측합니다(`vav_live_gl`·`telemetry_only` 모두 지원).
  - YUY2 vs NV21 포맷 시도/재시도 통계, GC/힙/`logcat` 스냅샷(`gc_logcat.txt`), `dumpsys SurfaceFlinger` 직접 + `.sf_req` 루트 폴백 수집을 추가했습니다.
  - HUD 실시간 계측(`A/R/D/F/N`) 및 `probe_boot.log` 1줄 요약(`P1_SUM`)을 출력합니다.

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

### 5. `v0.5.8` 실차 화면 vs `v0.5.9` 보정 시뮬레이션 비교 (36.6초 실차 주차 영상 리플레이)
실차 `v0.5.8` 주행 촬영 영상(`1140x720` 좌측 라이브 + `640x720` 우측 어라운드뷰)을 화면 투시 정류한 뒤 `v0.5.9` GPU 보정 파이프라인을 적용해 비교한 결과입니다. (해당 주행은 `debug_logging=off` 상태였으므로 궤적은 정류 영상의 2-DOF BEV 비주얼 오도메트리로 복원했습니다.)

- `t=13~18.5s` `D -> R` 변속 반대 스크롤 고착 해소, 흰색 주차선·주황 바닥 화살표·노란 스토퍼 선명도 개선 확인
![v0.5.8 실차 vs v0.5.9 시뮬레이션 비교](docs/images/05_v058_vs_v059_comparison.jpg)

![v0.5.9 전체 월드 BEV 모자이크 및 복원 궤적](docs/images/06_v059_world_mosaic.jpg)

---

## 모듈 설정 (`vav-probe/settings.json`)

| 키 | 기본값 | 설명 |
|---|---|---|
| `capture_mode` | `vav_live_gl` | 동작 모드 (`vav_live_gl`, `camera_api_replace`, `rearcam_id1_gl`, `telemetry_only`) |
| `layout_mode` | `split_1140_640` | 분할화면 레이아웃 (`1140x720 + 640x720` 좌측 순정 버튼 유지 / `1280x720 + 640x720` 전체화면) |
| `overlay_layer` | `rear_camera` | 윈도우 레이어 (`rear_camera` + `SplitScreenGuard` / `above_split` 2045/2046 시도 후 2035 폴백) |
| `preview_size` | `720x480` | 카메라 해상도 (`720x480`, `640x480`, `1280x720`, `default`) |
| `camera_latency_ms` | `60` | 카메라-CAN 지연 보정 (`0`, `30`, `60`, `120`, `200`, `350` ms) |
| `preview_format` | `default` | YUY2 (자동 + YUY2 재오픈 재시도, 권장; `nv21`/`yv12`는 Gen5W 진단 전용) |
| `live_rear_wedge` | `true` | 후방 범퍼 직후 라이브 바닥 스트립 합성 |
| `auto_fallback` | `true` | 3.0초 내 프레임 미수신 시 순정 Direct Display 자동 복귀 |
| `show_hud_badge` | `true` | 라이브 FPS / 기어 / 속도 / 조향각 / 누적거리 및 P1 계측(`A/R/D/F/N`) GL HUD 배지 표시 |
| `record_video` | `false` | 후진 시 좌측 카메라 + 우측 어라운드뷰 합성 `.mp4` USB 녹화 (실험적, 기본 off) |
| `enable_hscan` | `true` | `hscan_mux` 실시간 차속·조향각·기어 오도메트리 수신 |
| `debug_logging` | `false` | 세션 디렉터리/CSV/리포트/`.done` 기록 및 USB 동기화 활성화 (P1 계측 수집 시 `true`) |
| `force_fallback_test` | `false` | 1.0초 스트리밍 후 강제 순정 Direct Display 폴백 전환 검증용 테스트 토글 |

---

## 빌드 방법

Windows PowerShell에서 아래 명령을 실행하면 호스트 단위 테스트(`HostTests`), `d8 --min-api 19` 덱싱, 스텁 미혼입 검증, 패키지 서명 및 배포 ZIP 생성을 일괄 수행합니다.

```powershell
powershell -ExecutionPolicy Bypass -File scripts\package-usb.ps1
```

빌드 산출물 (`out\dist\`):
- `vav-probe-0.5.9-hmgapi-usb.zip` — HMG-API 앱의 **Check USB updates**로 설치
- `vav-probe-0.5.9-nemesis.zip` — NEMESIS USB 자동 설치
- `vav-probe-0.5.9-nemesis-package.zip` — 단일 NEMESIS 패키지 아카이브

---

## 설치 방법

### 방법 A: HMG-API USB 업데이트 (권장)
1. [Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.9-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다.
   - `USB:\HMGAPI\updates\vav-probe-0.5.9.zip`
   - `USB:\VAV_PROBE\.keep`
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.

### 방법 B: NEMESIS USB 자동 설치
1. `vav-probe-0.5.9-nemesis.zip`을 FAT32/exFAT USB 루트에 압축 해제합니다.
2. 차량 USB 포트에 연결해 NEMESIS 설치를 진행하고, 로그 동기화가 필요하면 USB 루트에 `VAV_PROBE` 폴더를 유지합니다.

---

## PC 오프라인 분석 / 캘리브레이션 도구

진단 녹화 모드(`camera_api_replace` 등)로 수집한 USB의 `VAV_PROBE\session-*` 세션을 PC에서 점검·오프라인 BEV 스티칭 검증할 수 있습니다.

```bash
python tools/inspect_probe.py <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS
python tools/build_vav_demo.py --session <USB_DRIVE>\VAV_PROBE\session-YYYYMMDD-HHMMSS --mode smooth
```
