# HKG Virtual Around View (`vav-probe` v0.5.17)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 궤적을 합성합니다.

---

## 문서 목차 (페이지별 안내)

| 페이지 | 내용 |
|---|---|
| [설치 · 빌드 · PC 도구](docs/install.md) | HMG-API / NEMESIS USB 설치, PowerShell 빌드, 오프라인 분석 도구 |
| [모듈 설정 가이드](docs/settings.md) | `vav-probe/settings.json` 및 차량 내 대시보드 앱(`어라운드뷰 설정`) 24개 옵션 안내 |
| [시뮬레이션 및 실차 검증](docs/simulation.md) | `v0.5.12` 실차 튜닝 분석, `v0.5.9` vs `v0.5.10` 실차 비교, BEV 모자이크·캘리브레이션 결과 |
| [버전별 변경 이력](docs/changelog.md) | `v0.5.0` ~ `v0.5.17` 상세 변경사항 및 실차 성능 지표 |

---

## 미리보기

![v0.5.12 실차 90도 후진 주차 4개 설정 조합 비교](docs/images/09_v0512_parking_runs_comparison.png)

기아 니로 EV 실차 `v0.5.12` 내장 USB `.mp4` 녹화(`10/10` 저장, `26.0~27.2 fps`, `drops 0`) 기반 조향비·요 트림·후륜 휠속도 4개 조합 비교 결과입니다. — [전체 실차 검증 및 `v0.5.9~v0.5.12` 비교 보기 ->](docs/simulation.md)

---

## 최신 버전 하이라이트 (`v0.5.17`)

- **DE22EV 6-제약 광학 재보정 · ABS `1/t` 꼬리 컷 · ES 2.0 Quality-Gated Z-Lock · PGS 검은 테두리 차단 ([VavCalibration](vav-probe/src/dev/hkgvav/probe/VavCalibration.java) + [OdometryTracker](vav-probe/src/dev/hkgvav/probe/OdometryTracker.java) + [VavMesh](vav-probe/src/dev/hkgvav/probe/VavMesh.java) + [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [CalibrationOverride](vav-probe/src/dev/hkgvav/probe/CalibrationOverride.java) + [cal_studio.py](tools/cal_studio.py))**:
  - **상단 대각선 기울기 해소**: 6-제약 최적화로 도출한 `DE22EV` 광학 파라미터(`FX=436.21`, `FY=346.20`, `K1=0.1339`, `K2=0.0685`, `PITCH=41.44°`, `CAM_Z=0.960 m`, `CAM_X=-0.760 m`)를 기본 탑재해 원거리 전단 왜곡과 상단 주차선 기울기를 교정했습니다.
  - **정지 직전 ABS `1/t` 꼬리 컷 & 저속 데드존**: 60-tooth ABS 휠센서 타임아웃으로 정지 후 남는 `1/t` 잔여 속도 꼬리(`dt/Δ(1/v) < 0.085 m`) 및 `0.20 km/h` 미만 미세 노이즈를 차단하고 정차 중 키프레임 합성을 중지해 `R ↔ D` 전환 직전 밀림/이중선을 제거했습니다.
  - **OpenGL ES 2.0 Quality-Gated Z-Lock & PGS 검은 테두리 차단**: 거리 기반 깊이 감쇠와 기어 전환 깊이 초기화를 제거하고 품질 깊이(`qDepth`)와 전진 `D` 기어 `DST_OVER`(`depthBias=+0.25`) 블렌딩으로 선명한 근거리 바닥을 보호하며(`FUSE_MAX_ALPHA=0.74`, `dBeh=0.20~1.75 m`, 키프레임 간격 `9 cm / 1.5°`), 순정 PGS 8방향 감지 + 어두운 드롭섀도(`max < 0.26`)까지 마스킹합니다.
  - **USB 무빌드 보정(`cal_override.json`) & PC 웹 캘리브레이션 스튜디오**: `tools/cal_studio.py`에서 실차 `.mp4` + CAN 세션을 60fps WebGL2(화질보간 포함)로 리플레이·자동보정하고, USB `VAV_PROBE/cal_override.json` 동기화만으로 재빌드 없이 차량에 즉시 적용할 수 있습니다.
- **제네시스 G70 (`IKPE2` / `tcc803x`) 해상도 · 초기 광학 프로파일 & USB 녹화 안정화 (`v0.5.16`)**:
  - `tcc803x`에서 `preview_size=default`("자동")가 HAL 기본값 `720x480`(가로줄 깨짐)으로 열리던 문제를 `1280x720` 명시 해석으로 해결했습니다.
  - KitKat `SoftAVCEncoder` `-27`(`AVCENC_BITSTREAM_BUFFER_FULL`) 오버플로를 줄이기 위해 SW 비트레이트를 하향(`900 → 550 kbps`)하고, `muxer.stop()`이 정상 종료된 유효 녹화 클립은 중간 코덱 오류가 나더라도 폐기하지 않고 보존합니다.
  - G70 실차 순정 가이드라인·수평선 기반 초기 광학 프로파일(`fx=400`, `fy=285`, `pitch=16°`, `CAM_X=-1.055 m`, `minVPx=340`)과 차종별 GLSL `uCamX` 유니폼을 도입해 가로 띠·범퍼 번짐을 교정했습니다 (`DE22EV` 니로 EV 프로젝션·동작 100% 동일 유지).
- **제네시스 G70 (`IKPE2` / `tcc803x`) 정식 CAN · 차량 제원 프로파일 & 런타임 자동 감지 (`v0.5.15`)**:
  - 실차 `hscan_mux` `2,183`패킷 분석으로 확정한 G70 전용 매핑(`0x6E` 4륜 휠속도, `0x53` 조향각 `±446°`, `0x5E` 기어 `P/D/N/R`)과 G70 차체 제원(`wheelbase=2.835 m` 등)을 탑재하고, 부팅 프로파일 선택 및 제로-할당 런타임 자동 전환을 지원합니다.
- **카메라 피치/요 기본 보정 & 4륜 아커만 조향비 학습 `v2` (`VavCalibration` + `VavMesh` + `OnlineSteerCalibrator`)**:
  - 동적 피치 트림(`pitch_offset_deg`, 기본 `+2.0°`)과 요 트림 기본값(`yaw_offset_deg`, 기본 `-2.0°`)으로 사다리꼴 왜곡(`2.47 m → 2.50 m`)을 기본 설정에서 해소하고, 4륜 아커만 정확해(`solveAckermannSteerDeg`, `auto_cal.txt` `v=2`)로 실차 `sr=13.27`에 수렴합니다 (`24`개 설정 대시보드 지원).
- **주행 중 `R ↔ D` 롤링 변속 이중선(고스팅) 완화 & `system_server` 무접촉 핸드오버 (`OdometryTracker` + `VavGlRenderer` + `RearCameraHooks`)**:
  - 변속 불확실 구간/반전 직후 `2`프레임 FBO 퓨징 정지 + depth-only 클리어로 이중선 잔상을 억제하며, `rearcamera` 내 조기 `CameraService` 기동·`500 ms` 핸드오버 폴링·비정상 CAN 자동 동결 경고·`tcc803x` `RearCamera` 리플렉션 호환을 제공합니다.
- **이전 주요 기반 (`v0.5.10 ~ v0.5.12`)**: `earlycamera` 핸드오버 보호 게이트, Mali-400 `windowSurface` 선행 대기(`drops=0`), `VavDashboard.apk` 내장 대시보드, USB `.mp4` 녹화(`512x192@10fps`, `10/10` 저장 성공).

[전체 변경 이력 보기](docs/changelog.md) · [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)

---

## `v0.5.12` 실차 튜닝 분석 리포트 (조향비 · 카메라 요 트림 · 후륜 휠속도)

기아 니로 EV 실차에서 대시보드 앱(`어라운드뷰 설정`)으로 조향비(`sr`), 카메라 요 트림(`yaw_offset_deg`), 후륜 휠속도 가중치(`wheel_diff_weight`)를 실시간 변경하며 수집한 **15개 세션(`session-20261202-21*`) · 10개 USB `.mp4` 녹화**를 정밀 계측한 결과입니다.

- **시스템 안정성 확인**: `10/10` USB `.mp4`(`512x192@10fps`) 전량 저장 성공(`drops=0`, 주차 중 `26.0~27.2 fps`), 이전 `open.before_bypass` 경로 Mali 데드락 `4/4` 해소, 대시보드 실시간 설정 반영 및 `readyBanner` 정상 동작 확인 (`#09` 진입 직후 `0frames_350ms` 재시도 1회도 `1.38초` 내 자동 복구).

### 1) 카메라 요 트림(`yaw_offset_deg`) & 피치(`PITCH_DEG`) 사다리꼴 착시

![카메라 요 트림 및 피치 사다리꼴 분석](docs/images/08_v0512_yaw_and_pitch_analysis.png)

| 영상 (세션) | `yaw_offset_deg` | 뒤쪽 가로선 기울기 (`0°`=수평) | 좌·우 중심축 | 판정 |
|---|---:|---:|---:|---|
| `_04.mp4` (`-007`) | `0.0°` (기본값) | `+2.20°` (우상향 `/`) | `+1.58°` | 약간 반시계 편향 · 좌측만 직선 착시 |
| `_06.mp4` (`-011`) | `-0.5°` | `+1.91°` (우상향 `/`) | `-0.76°` | `0.0°`와 차이 미미 |
| `_07.mp4` (`-012`) | **`-3.0°`** ★ | **`+0.50°` (거의 수평)** | **`-0.15°`** | **가로선·중심축 가장 정확** |
| `_08.mp4` (`-013`) | `+3.0°` | `+5.04°` (심한 우상향) | `+2.33°` | 반대 방향 (기울기 2배 악화) |

- 실제 카메라 피치가 `PITCH_DEG = 39.8°`보다 약 `+1.5° ~ +2.0°` 더 아래를 향하고 있어 먼 쪽(하단) 주차선 폭이 `2.55m → 2.76m`로 벌어지는 대칭 사다리꼴(`좌 -3~-4° / 우 +3~+4°`)이 존재하며, 여기에 `YAW_DEG`의 `+2.0° ~ +2.5°` 반시계 편향이 합산되어 `yaw=0.0°`에서는 왼쪽만 직선처럼 보이고 오른쪽이 2배 번지는 현상이 발생합니다.

### 2) 실차 90° 후진 주차 4개 설정 조합 비교 (`#01`, `#03`, `#09`, `#10`)

*(상단 [미리보기](#미리보기) 이미지 기준 비교 표)*

| 영상 (세션) | 설정 (`sr` / `yawOff` / `wDiff`) | 주행거리 (기어전환) | 누적 `Δψ` | 90° 직교 오차 | 시각적 평가 |
|---|---|---|---:|---:|---|
| `_01.mp4` (`-004`) | `auto(13.43→13.63)` / `0.0°` / `45%` | `10.51m` (R→D→R) | `-93.9°` | `-4.7°` (부족회전) | 90° 코너 살짝 덜 돌아감 + 우측선 번짐 |
| `_03.mp4` (`-006`) | `13.30(수동)` / `0.0°` / `45%` | `10.27m` (R→D→R) | `-87.0°` | **`-0.7°` (정확)** | 90° 직교 최상, `yaw=0°`로 우측선 약간 번짐 |
| **`_09.mp4` (`-014`)** | **`13.30(수동)` / `-3.0°` / `45%`** | `13.19m` (R→D→R) | `-89.8°` | **`-1.0°` (정확)** | **★ 종합 최고**: 좌·우 단일선 선명 / 뒤쪽선 수평 |
| `_10.mp4` (`-015`) | `13.30(수동)` / `0.0°` / `70%` | `13.62m` (4회 전환) | `-91.9°` | `-1.5°~-2.0°` | 다회 전후진 선 유지 양호, `wDiff 70%`로 `#03` 대비 덜 꺾임 |

### 3) 4바퀴 아커만 기구학 검증 — 왜 `auto`와 `wDiff 70%`가 덜 돌아갔는가?

![4바퀴 아커만 기구학 검증](docs/images/10_v0512_ackermann_4wheel_analysis.png)

- 4개 세션 모두 직진 시 전/후륜 속도비 `vf/vr = 1.0000`으로 타이어 반경 오차가 `0%`이며, 풀락 선회(`|SAS| >= 400°`)에서 **윤거와 무관한 전/후륜 속도비 `vf/vr`**로 역산한 실제 조향비는 `13.30 / 13.18 / 13.34 / 13.31`(평균 **`13.28 ≈ 13.30`**)입니다.
- 반면 에폭시 바닥 풀락 선회 시 **후륜 휠속도 차 `(RR-RL)/1.580`**는 회전율을 `4~5%` 작게(`13.60 ~ 13.95`, 유효 윤거 `~1.515m` 효과) 읽어, `auto` 모드가 조향비를 `13.5~13.6`으로 상향 학습했고 `wDiff 70%`(`_10.mp4`) 역시 속도 램프(`1.2~2.5 kph`) 초입 특성상 `45%` 대비 `-0.8°`만 부족회전 방향으로 당겼습니다.

### 대시보드 기본 설정 (`v0.5.17` 반영 완료)

`v0.5.17`부터 아래 교정값이 **기본값으로 자동 적용**됩니다 (`steer_ratio=auto(v2)`, `yaw_offset_deg=-2.0°`, `pitch_offset_deg=+2.0°`, `wheel_diff_weight=45%`, `preview_size=default`).

| 설정 항목 | 기본/권장값 | 이유 |
|---|---|---|
| **조향비 (`steer_ratio`)** | **`auto` (`v2`, 기준 `13.3`)** | 4륜 아커만 `vf/vr` + `EFFECTIVE_REAR_TRACK_M=1.515`로 실차 `13.27` 자동 수렴 |
| **카메라 요 · 피치 트림** | **`yaw -2.0°` / `pitch +2.0°`** | 뒤쪽 가로선 수평 + 사다리꼴 왜곡(`2.47→2.50 m`) · 우측 번짐 해소 |
| **후륜 휠속도 가중치 (`wheel_diff_weight`)** | **`45%`** | 유효 윤거 `1.515 m` 적용으로 `auto`와 조향각 단독 사이에서 일관 정합 |
| **카메라 입력 해상도 (`preview_size`)** | **`default` (자동)** | `tcc897x`는 `720x480`, `tcc803x`는 `1280x720` 자동 적용 |

---

## 빠른 시작 (HMG-API USB 설치)

1. [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.17-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다 (`USB:\HMGAPI\updates\vav-probe-0.5.17.zip`, `USB:\VAV_PROBE\.keep`).
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. 설치 후 전체 앱 메뉴(또는 ★ 사용자 버튼 설정)에서 **어라운드뷰 설정**을 열어 튜닝할 수 있으며, NEMESIS 설치 및 소스 빌드 방법은 [상세 설치·빌드 가이드](docs/install.md)를 참고하세요.

> **참고**: `record_video` USB 녹화 기능은 `v0.5.10` (`6/6회`) 및 `v0.5.12` (`10/10회`, `512x192@10fps` H.264 `.mp4`, 주차 중 `26.0~27.2 fps`, `drops 0`) 실차 검증이 완료되었습니다 (기본값 `false`). 자세한 내용은 [설정 가이드](docs/settings.md)와 [변경 이력](docs/changelog.md)을 참고하세요.
