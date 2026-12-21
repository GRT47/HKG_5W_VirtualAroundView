# HKG Virtual Around View (`vav-probe` v0.5.24)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 궤적을 합성합니다.

---

## 문서 목차 (페이지별 안내)

| 페이지 | 내용 |
|---|---|
| [설치 · 빌드 · PC 도구](docs/install.md) | HMG-API / NEMESIS USB 설치, PowerShell 빌드, 오프라인 분석 도구 |
| [모듈 설정 가이드](docs/settings.md) | `vav-probe/settings.json` 및 차량 내 대시보드 앱(`어라운드뷰 설정`) 27개 옵션 안내 |
| [시뮬레이션 및 실차 검증](docs/simulation.md) | `v0.5.17/v0.5.18` 전·후 비교, `v0.5.12` 튜닝 분석, `v0.5.9` vs `v0.5.10` 실차 비교, BEV 모자이크·캘리브레이션 결과 |
| [버전별 변경 이력](docs/changelog.md) | `v0.5.0` ~ `v0.5.24` 상세 변경사항 및 실차 성능 지표 |

---

## 미리보기 (`v0.5.16` Before vs `v0.5.17 / v0.5.18` After)

![실차 동일 주행영상 기준 전후 개선 비교 (vav_20261211_225108_198_03.mp4)](docs/images/11_v0518_before_after_comparison.png)

기아 니로 EV 실차 야간 90° 후진 주차 녹화(`vav_20261211_225108_198_03.mp4`, `280`프레임 · `2.18 MB`, 주행거리 `9.43 m`, 누적 요 `Δψ -85.7°`, 첫 화면 `616 ms`, `drops=0`)의 **동일 HSCAN 텔레메트리 및 카메라 영상**을 기준으로 `v0.5.16` 구 광학·깊이감쇠 파이프라인과 `v0.5.17` 실차 개선 결과를 비교한 뒤, `v0.5.18`에서 프레임 끊김·야간 GPU 부하·GC 멈춤 해소 및 실시간 녹화 상태 표시까지 확장했습니다. — [상세 실차 검증 (`v0.5.9~v0.5.18`) 보기 ->](docs/simulation.md)

| 비교 항목 | Before (`v0.5.16` 동일 영상 재현) | After (`v0.5.17` 실차 · `v0.5.18` 최적화/UI) |
|---|---|---|
| **상단 가로 주차선 기울기** | `+4.92°` 대각선 기울기 (원거리 10~12% 축소) | **`+0.77°` 수평 정렬** (기울기 **84% 개선**) |
| **좌·우 주차선 정렬 & 폭** | `2.14 m → 1.97 m` 아래로 좁아지며 휘어짐 | **`2.28 m` 직선·평행 유지** 및 `90°` 직각 코너 |
| **키프레임 덧칠 · 재합성 뭉개짐** | `88`회 중복 덧칠 + 깊이 감쇠로 선명도 저하 | **Quality-Gated Z-Lock `60`회 (`-32% KF`)** + PGS 검은 테두리 차단 |
| **간헐적 프레임 끊김 · GC** | `intP95 72.7 ms`, `max 254 ms` (`10초마다 4.3MB GC`) | **`v0.5.18` 2단계 녹화 리드백 · 야간 `FS_WEDGE` 절감 · 제로-할당 CSV/HUD · HUD 핑퐁 · `FramePacer` 복구** |
| **녹화 상태 확인 UI** | 좌상단 HUD 텍스트 `REC \|` 만 표시 | **우상단 점멸 `● 녹화중 MM:SS` 배지 + 2단계 배너(`내부 저장 · USB 복사중... → USB 저장 완료 · 분리 가능`)** |

---

## v0.5.24 아반떼 CN7 호환성 업데이트

**CN7의 후측방 경고 표시와 주행 중 자동 종료는 실차 검증 전입니다.** 경고 표시가 확인되기 전에는 순정 화면을 사용하는 **순정+CAN** 모드를 권장합니다. VAV의 우측 탑뷰는 이전에 촬영한 바닥을 합성하므로 현재 장애물의 위치를 보장하지 않습니다.

- CN7에서는 순정 카메라 창의 UI 아래에 영상을 배치합니다. 창 구조를 확인할 수 없으면 순정 미리보기를 유지합니다.
- 차량 CAN 프로파일은 **자동**을 선택하세요. `CN7.` 제품명에서 전용 `cn7` 보정을 선택하며, G70과 동일한 기어 신호를 읽습니다. 녹화 중 표시가 반복해서 지연되면 녹화 빈도를 낮춥니다.
- [Cal Studio에서 CN7 영상과 로그 열기](docs/install.md#cn7-cal-studio) · [적용 범위와 검증 내역](docs/changelog.md)

## 이전 버전 하이라이트

- **흰 주차선/빨간 바닥 경계 침식 해소 (`v0.5.23`, [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](tools/cal_studio.py))**:
  - `rSolid` 가드 도입 후 흰 주차선과 빨간 바닥 경계의 흰 픽셀이 `isRD` 이웃 팽창으로 깎여 사선 톱니로 끊기던 현상을 무채색 밝은 픽셀(`isNW`) 보호 조건으로 해결했습니다 (`214516_01@70s` 기준 빨간 바닥 인접 흰 주차선 삭제율 `99.5% → 0.0%`, 적색 PGS 유도선 코어 `100.0%` 차단 유지).
- **저장된 CAN 프로파일 초기화(`can_profile_reset`) 추가 & 표시 정리 (`v0.5.23`, [settings.json](vav-probe/settings.json) + [DashboardActivity](vav-probe/app/java/dev/hkgvav/dashboard/DashboardActivity.java) + [DashboardModel](vav-probe/app/java/dev/hkgvav/dashboard/DashboardModel.java) + [RearCameraHooks](vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java))**:
  - 대시보드 `핵심 · 보정` 탭에 **`저장된 CAN 프로파일 초기화`(`can_profile_reset`)** 토글을 추가하고, **`기본값 복원`** 실행 시에도 `auto_can_profile.json`과 `can_learn_status.txt`를 삭제해 자동 감지를 처음부터 재시작하도록 수정했습니다 (`27`개 설정). `profile_id == "learned"`일 때 `자동감지: learned` 대신 `학습됨: learned`로 일관 표시되도록 정리했습니다.
- **CAN 학습 모드 멀티 프로세스 오염 수정 & `gear_r_preopen` 내비 깜빡임 차단 (`v0.5.22`, [RearCameraHooks](vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java) + [HscanTelemetry](vav-probe/src/dev/hkgvav/probe/HscanTelemetry.java))**:
  - `onConfigOrEnableChanged()`에 `if (!installed || mod == null) return;` 가드를 추가해 `rearcamera` 외 프로세스가 `can_learn_status.txt`를 `HSCAN 소켓 미준비`로 덮어쓰며 학습을 중단시키던 이슈(#4)를 수정했습니다.
  - `gear_r_preopen`에서 순정 `RearCamera.open()` 확인(`stockAdopted`) 전에 `1780x720` 오버레이(`ty=2045`)와 `SplitScreenGuard`를 먼저 띄우던 경로를 제거하고, `HscanTelemetry`에 `gear==7` 2연속 디바운스 및 재연결 시 기어 상태 초기화를 추가해 내비 사용 중 화면 깜빡임을 원천 차단했습니다.
- **빨간색/벽돌색 주차칸 바닥 검은 깨짐 수정 (`v0.5.22`, [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](tools/cal_studio.py))**:
  - 기존 `isRB()` 적색 조건이 넓은 빨간 에폭시 주차칸 바닥까지 PGS 유도선으로 오인해 검은 구멍으로 날리던 문제를(`v5@32s` 기준 `82.6%` 삭제), `isBL`/`isRD` 분리 및 넓은 단색 영역(`rSolid`, 4대각 `2.4x` 중 3개 이상) 보존 가드로 해결했습니다 (실제 얇은 적색 PGS 유도선은 `100%` 계속 차단, 주차칸 바닥 삭제율 `82.6% → 10.2%`).
- **다중 차량 CAN 자동 감지 개선 & 아반떼 CN7(2020) 대응 (`v0.5.21`, [CanSignals](vav-probe/src/dev/hkgvav/probe/CanSignals.java) + [VehicleProfile](vav-probe/src/dev/hkgvav/probe/VehicleProfile.java) + [CanProfileStore](vav-probe/src/dev/hkgvav/probe/CanProfileStore.java))**:
  - 기존 `NIRO_EV → IKPE2` 단방향·이상값(`whlBadStreak`) 전용 자동 감지가 아반떼 CN7(`tcc897x`이나 `IKPE2` CAN 맵 `0x6E`/`0x53`/`0x5E` 사용, `0x29`/`0x46` 전부 `0x00`)에서 전환되지 않던 이슈(#4)를 해결했습니다.
  - 생존성(`whlZeroStreak`/`sasZeroStreak`)과 롤링 변화(`frameChanged`), `SAS b[3]==0x07` 시그니처를 기반으로 `DE22EV`/`IKPE2`/저장된 `learned` 프로파일을 양방향 자동 감지하고 `auto_can_profile.json`에 영속화합니다 (실제 CN7 `hscan.bin` 리플레이 `de22ev → ikpe2`, `bad=0`, `GEAR=0,5,6,7,14` 검증 완료).
- **신규 차종용 가이드 `CAN 학습 모드` & 대시보드 설정 추가 (`v0.5.21`, [CanLearner](vav-probe/src/dev/hkgvav/probe/CanLearner.java) + [DashboardActivity](vav-probe/app/java/dev/hkgvav/dashboard/DashboardActivity.java) + [settings.json](vav-probe/settings.json))**:
  - 대시보드 `핵심 · 보정` 탭에 **`차량 CAN 자동 감지` (`can_profile_mode`: 자동 / DE22EV / IKPE2 / 학습값)** 및 **`CAN 학습 모드` (`can_learn_mode`, 기본 `false`)** 를 추가했습니다 (`26`개 설정).
  - 학습 시작 전 **전·후진 2~3m 이상 이동 가능한 안전 평지 주의 팝업**을 먼저 표시하며, 확인 후 정차(`P→R→N→D→P`, 핸들 정중앙/좌/우) → 저속 이동(전진/후진 2~3m 후 정지) 10단계를 상단 플로팅 배너(`R` 화면 유지)와 실시간 진행 창으로 안내해 기어 맵·`SAS` 극성(`sasSign`)·`WHL_SPD11`을 자동 학습·저장합니다.
- **Mali-400 `VAVBG_FS` 셰이더 변수 중복(`sD2`) 핫픽스 & 호스트 GLSL 정적 검증 (`v0.5.20`, [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [HostTests](tests/dev/hkgvav/probe/HostTests.java))**:
  - `v0.5.19` 실차 검증에서 발견된 `FS_VAV_BG` 2링 대각 샘플 변수명 중복(`sD2` 재선언으로 순정 화면 안전 폴백)을 수정하고, `HostTests`에 전 셰이더(`VS_*`/`FS_*`) 중괄호·스코프별 중복 선언 정적 검증(`GLSL shader sanity`)을 영구 추가했습니다. 실차 `DE22EV` 확인 결과 `CameraType=0: CVBS direct`, `RvmGuideLineState=0x00 (Not used)` 및 USB `2.5s` 동기화 검증이 완료되어 임시 `hide_pgs_test` 테스트 옵션은 완전히 제거했습니다 (`cal_studio.py` 동일 동기화).
- **PGS 주차 가이드선 드롭섀도 차단 & BEV 내부 절단틈 보간 (`v0.5.19 / v0.5.20`, [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](tools/cal_studio.py))**:
  - `FS_FUSE`의 PGS 색 마스크(`isYL` 포화·주황 보정, `isRB` 경계 확장, `ySolid` `2.4x`)와 반투명 어두운 그림자 테두리(`max < 0.36`, 8-tap gapless 검사)를 강화해 Z-Lock 키프레임에 검은·노란 잔상이 영구 각인되지 않도록 차단했습니다.
  - 모자이크 합성 후 `FS_VAV_BG` 단계에서 `a < 0.22`인 빈 픽셀 중 양쪽 대칭 방향(좌우·상하·대각)에 정상 바닥이 존재하는 **가이드선 내부 잘림 틈**만 선택적으로 보간해 외곽 경계 번짐이나 정상 바닥 프레임 저하 없이 끊긴 주차선·바닥을 자연스럽게 이어 줍니다 (`FS_WEDGE` 8-tap 확장·밝은 샘플 우선 보간 병행).
- **USB 실제 저장 검증 2단계 배너 & MP4 우선 고속 동기화 (`v0.5.19`, [sync-probe.sh](vav-probe/bin/sync-probe.sh) + [VavVideoRecorder](vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java) + [RecordingPolicy](vav-probe/src/dev/hkgvav/probe/RecordingPolicy.java))**:
  - 기존에는 내부 저장소(`/data/hmgapi/.../recordings/*.mp4`) 저장 직후 배너가 뜨고 USB 복사·`sync`는 약 7~10초 뒤에 끝나, 배너만 보고 USB를 분리하면 최신 영상이 누락되던 문제를 해결했습니다.
  - `sync-probe.sh` 폴링 주기를 `5s → 2s`로 단축하고 `recordings/*.mp4` 복사 + `sync`를 `logcat`/`dmesg`/세션 폴더보다 **최우선**으로 처리해 `1~3초` 내 USB 기록을 마친 뒤 `.usb_sync_done` 마커를 기록합니다.
  - 종료 배너도 **`내부 저장 완료 (용량 · 시간) · USB 복사중...`**(황색) → `sync` 완료 시 **`USB 저장 완료 · 분리 가능 (용량 · 시간)`**(녹색) 2단계로 분리했으며, USB 미연결 상태(`.usb_state=none`)에서는 즉시 `USB 미연결`을 안내합니다.
- **실차 간헐적 끊김 · 프레임 드랍 · 야간 Mali 부하 · GC 멈춤 해소 (`v0.5.18`, [VavGlEngine](vav-probe/src/dev/hkgvav/probe/VavGlEngine.java) + [VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [VavVideoRecorder](vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java) + [ProbeSession](vav-probe/src/dev/hkgvav/probe/ProbeSession.java) + [FramePacer](vav-probe/src/dev/hkgvav/probe/FramePacer.java))**:
  - **2단계 비동기 녹화 리드백 파이프라인**: USB `.mp4` 녹화 중 `glReadPixels()` 동기 파이프라인 스톨을 피하기 위해 FBO 렌더(`drawEncoderFrameToFbo`)와 픽셀 리드백(`readbackEncoderFbo`)을 분리해 스킵되는 홀수 필드 유휴 시간/다음 프레임 전에 회수합니다.
  - **야간 `FS_WEDGE` OES 텍스처 부하 제거 & HUD 더블 버퍼링**: 매 프레임 실행되는 `FS_WEDGE`의 어두운 픽셀 추가 4-tap 검사 분기를 제거하고(`FS_FUSE` 키프레임 전용 + 임계값 `< 0.20`), HUD 배지는 2장 핑퐁 더블 버퍼(`500 ms` 주기)로 교체해 GPU 동기 대기를 없앴습니다.
  - **제로-할당 CSV & HUD 포매팅 / `FramePacer` 더블 드롭 복구**: `debug_logging` CAN CSV 행 생성과 HUD 문자열 포매팅을 재사용 `StringBuilder`/바이트 버퍼로 전환해 Dalvik `70~150 ms` GC 멈춤을 억제하고, GL 스톨 후(`>= 38 ms`) 홀수 필드가 연쇄 스킵되지 않도록 벽시계 복구를 추가했습니다.
  - **실시간 녹화 상태 표시 · 종료/저장중/USB 검증 배너 ([VavGlRenderer](vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [ReadyBanner](vav-probe/src/dev/hkgvav/probe/ReadyBanner.java) + [VavVideoRecorder](vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java) + [RecordingPolicy](vav-probe/src/dev/hkgvav/probe/RecordingPolicy.java))**: 후진 카메라 좌측 뷰 우상단에 점멸 `녹화중 MM:SS` 필 배지(`REC_STATE_*`)를 표시하며, 후진 해제/종료 시 화면 상단 오버레이로 `녹화 종료 · 저장중...` -> `내부 저장 완료 · USB 복사중...` -> `USB 저장 완료 · 분리 가능 (용량 · 시간)` / `미저장` / `실패` 상태를 색상 구분 배너로 안내합니다 (녹화 파일 자체에는 인코딩하지 않음).
- **DE22EV 6-제약 광학 재보정 · ABS `1/t` 꼬리 컷 · ES 2.0 Quality-Gated Z-Lock · PGS 검은 테두리 차단 (`v0.5.17`)**:
  - **상단 대각선 기울기 해소**: 6-제약 최적화로 도출한 `DE22EV` 광학 파라미터(`FX=436.21`, `FY=346.20`, `K1=0.1339`, `K2=0.0685`, `PITCH=41.44°`, `CAM_Z=0.960 m`, `CAM_X=-0.760 m`)를 기본 탑재해 원거리 전단 왜곡과 상단 주차선 기울기를 교정했습니다.
  - **정지 직전 ABS `1/t` 꼬리 컷 & 저속 데드존**: 60-tooth ABS 휠센서 타임아웃으로 정지 후 남는 `1/t` 잔여 속도 꼬리(`dt/Δ(1/v) < 0.085 m`) 및 `0.20 km/h` 미만 미세 노이즈를 차단하고 정차 중 키프레임 합성을 중지해 `R ↔ D` 전환 직전 밀림/이중선을 제거했습니다.
  - **OpenGL ES 2.0 Quality-Gated Z-Lock & PGS 검은 테두리 차단**: 거리 기반 깊이 감쇠와 기어 전환 깊이 초기화를 제거하고 품질 깊이(`qDepth`)와 전진 `D` 기어 `DST_OVER`(`depthBias=+0.25`) 블렌딩으로 선명한 근거리 바닥을 보호하며(`FUSE_MAX_ALPHA=0.74`, `dBeh=0.20~1.75 m`, 키프레임 간격 `9 cm / 1.5°`), 순정 PGS 8방향 감지 + 어두운 드롭섀도(`max < 0.20`)까지 마스킹합니다.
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

### 대시보드 기본 설정 (`v0.5.20` 반영 완료)

`v0.5.20`부터 아래 교정값이 **기본값으로 자동 적용**됩니다 (`steer_ratio=auto(v2)`, `yaw_offset_deg=-2.0°`, `pitch_offset_deg=+2.0°`, `wheel_diff_weight=45%`, `preview_size=default`).

| 설정 항목 | 기본/권장값 | 이유 |
|---|---|---|
| **조향비 (`steer_ratio`)** | **`auto` (`v2`, 기준 `13.3`)** | 4륜 아커만 `vf/vr` + `EFFECTIVE_REAR_TRACK_M=1.515`로 실차 `13.27` 자동 수렴 |
| **카메라 요 · 피치 트림** | **`yaw -2.0°` / `pitch +2.0°`** | 뒤쪽 가로선 수평 + 사다리꼴 왜곡(`2.47→2.50 m`) · 우측 번짐 해소 |
| **후륜 휠속도 가중치 (`wheel_diff_weight`)** | **`45%`** | 유효 윤거 `1.515 m` 적용으로 `auto`와 조향각 단독 사이에서 일관 정합 |
| **카메라 입력 해상도 (`preview_size`)** | **`default` (자동)** | `tcc897x`는 `720x480`, `tcc803x`는 `1280x720` 자동 적용 |

---

## 빠른 시작 (HMG-API USB 설치)

1. [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases/tag/v0.5.24)에서 `vav-probe-0.5.24-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다 (`USB:\HMGAPI\updates\vav-probe-0.5.24.zip`, `USB:\VAV_PROBE\.keep`).
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. 설치 후 전체 앱 메뉴(또는 ★ 사용자 버튼 설정)에서 **어라운드뷰 설정**을 열어 튜닝할 수 있으며, NEMESIS 설치 및 소스 빌드 방법은 [상세 설치·빌드 가이드](docs/install.md)를 참고하세요.

> **참고**: `record_video` USB 녹화 기능은 `v0.5.10` (`6/6회`) 및 `v0.5.12` (`10/10회`, `512x192@10fps` H.264 `.mp4`, 주차 중 `26.0~27.2 fps`, `drops 0`) 실차 검증이 완료되었습니다 (기본값 `false`). 자세한 내용은 [설정 가이드](docs/settings.md)와 [변경 이력](docs/changelog.md)을 참고하세요.
