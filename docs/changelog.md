[홈 (README)](../README.md) · [설치 · 빌드](install.md) · [설정 가이드](settings.md) · [시뮬레이션](simulation.md) · **변경 이력**

---

# 버전별 변경 이력

## v0.5.24 — 아반떼 CN7 순정 화면 연동 및 CAN 보정 분리

- [이슈 #4](https://github.com/GRT47/HKG_5W_VirtualAroundView/issues/4#issuecomment-7907952198)의 원본 HSCAN 3개를 재생했습니다. 5,280패킷 중 0x5E의 880건이 앱 기록과 일치했고 변속 메모의 순서도 확인했습니다. 이전 학습 모드 CSV의 14는 변환 후 값일 수 있습니다. 기존 기어 위치와 P/R/N/D 값 0/7/6/5를 유지하고, 검증한 위치·값과 충돌하는 CN7 학습 결과를 거릅니다. CSV에 마지막 기어 원본 바이트를, 보고서에 위치와 변환 규칙을 추가했습니다.
- `CN7.` 제품명에서 G70과 별도의 `cn7` 보정을 사용합니다. 축거 2,720mm와 16인치 기준 전후 윤거 1,585/1,596mm는 [현대차 CN7 사용설명서 차량 제원](https://ownersmanual.hyundai.com/full_pdf/CN7/2020/ko_KR#page=15)을 따릅니다. 장착 휠은 확인되지 않았습니다. 광학값, 오버행, 유효 윤거 등은 기존 IKPE2 초기값을 사용합니다. Cal Studio도 보고서로 차종을 구분합니다.
- CN7 라이브 모드에서 순정 카메라 열기와 화면 초기화를 기다립니다. 호환되는 순정 창의 UI 아래에 별도 영상 표면을 추가합니다. 창이 사라지면 VAV 세션을 정리합니다. D에서 유효한 4륜 평균 10km/h 이상이 연속 관측되고 순정 카메라 상태가 켜짐에서 꺼짐으로 바뀐 경우 누락된 종료 처리를 보완합니다. 속도만으로 화면을 강제 종료하지 않습니다.
- CN7에서 렌더 간격이 1초 안에 두 번 이상 70ms 이상으로 늘어나면 녹화 프레임의 최소 간격을 95ms에서 190ms로 늘립니다. 3초 동안 회복되면 복구합니다. 표시 지연의 실제 개선 폭은 실차 확인이 필요합니다.
- CN7의 순정 후측방 경고, 화면 전환, 속도에 따른 자동 종료는 실차 확인 전입니다. 전후방 주차센서 거리 표시는 이번 배포에 포함하지 않았습니다.

## v0.5.23 — 흰/빨간 주차선 경계 침식 해소 & 저장된 CAN 프로파일 초기화

- **흰 주차선/빨간 바닥 경계 침식 해소 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](../tools/cal_studio.py))**:
  - `isRD` 8-tap 이웃 팽창이 빨간 바닥 옆 무채색 밝은 흰 주차선 픽셀까지 삭제(`214516_01@70s` 기준 `99.5%` 삭제)하던 문제를 `isNW(vec3 c)`(`min > 0.42 && max-min < 0.18`) 가드로 해결했습니다 (`99.5% → 0.0%` 삭제, 실제 적색 PGS 유도선 코어 `487/487 = 100.0%` 차단 유지, `cal_studio.py` 3개 셰이더 동일 반영).
- **저장된 CAN 프로파일 초기화 (`26 → 27`개 설정) & 라벨 일관화 ([settings.json](../vav-probe/settings.json) + [DashboardModel.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardModel.java) + [DashboardActivity.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardActivity.java) + [RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java))**:
  - `기본값 복원`과 모드 재설치 후에도 `/data/hmgapi/public/vav_probe/auto_can_profile.json`이 남아 `learned`가 계속 로드되던 문제를 해결하기 위해 `can_profile_reset` 토글을 추가하고, `기본값 복원` 시에도 `resetSavedCanProfile()`을 호출해 저장 파일 삭제 후 자동 감지를 재시작하도록 수정했습니다.
  - `parseCanProfileSummary()`에서 `profile_id == "learned"`이면 `source` 값과 무관하게 `학습됨`으로 표기하도록 통일했습니다.

---

## v0.5.22 — CAN 학습 중단·내비 깜빡임·빨간 주차칸 검은 깨짐 수정 (이슈 #4 후속)

- **CAN 학습 모드 멀티 프로세스 오염 수정 ([RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java))**:
  - `VavProbeEntry.onSettingsChanged()`가 `RearCameraHooks.install()`이 실행되지 않은 프로세스에서도 `onConfigOrEnableChanged()`를 호출하며 `can_learn_status.txt`를 `HSCAN 소켓이 아직 준비되지 않았습니다.`로 덮어쓰고, 이를 읽은 대시보드가 `can_learn_mode=false`를 저장해 학습을 취소시키던 문제를 `if (!installed || mod == null) return;` 가드로 수정했습니다.
- **내비 사용 중 어라운드뷰 팝업 / 5W 깜빡임 차단 ([RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java) + [HscanTelemetry.java](../vav-probe/src/dev/hkgvav/probe/HscanTelemetry.java))**:
  - CN7 실차 로그(`session-122~124`, `duration=182~544ms`, `rear_gear_api=0`, `rcOpenIn=na`, `connects=36`)에서 `gear_r_preopen`이 `0x5E` 단발 `7` 신호만으로 `1780x720` 오버레이(`ty=2045`)와 `SplitScreenGuard`를 먼저 띄웠다 내리며 화면을 깜빡이게 하던 문제를 수정했습니다.
  - `stockAdopted`(순정 `RearCamera.open()` 호출 확인) 전에는 카메라 사전 오픈만 조용히 수행하고 오버레이/분할화면 숨김은 실행하지 않으며, `PREOPEN_HSCAN_GUARD_MS`를 `3500 → 1800 ms`로 줄이고 `HscanTelemetry`에 `gear==7` 2연속 샘플 디바운스(`GEAR_R_DEBOUNCE_SAMPLES = 2`) 및 재연결 시 기어 상태 초기화를 추가했습니다.
- **빨간색/벽돌색 주차칸 바닥 검은 깨짐 수정 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](../tools/cal_studio.py))**:
  - 실측 CN7 `v5@32s` 빨간 바닥 중앙(`RGB=0.604, 0.275, 0.204`)이 기존 `isRB()` 적색 조건과 8-tap 팽창으로 **`82.6%`** 삭제되던 문제를, `isBL`/`isRD` 분리 + 넓은 단색 적색 영역 보존(`rSolid`: `±2.4x` 4대각 중 `3`개 이상 적색) 가드로 해결했습니다 (`v5@32s` 삭제율 `82.6% → 10.2%`, `v1@14s` `15.9% → 6.5%`, 실제 얇은 적색 PGS 유도선 `450/450 = 100.0%` 차단 유지).
  - `FS_FUSE` 드롭섀도(`max < 0.36`) 검사에서도 적색 바닥 인접 어두운 경계를 보존하고, `tools/cal_studio.py`의 3개 셰이더(`isRB → isBL/isRD + rSolid`)를 동일하게 동기화했습니다.
- **회귀 테스트 추가 ([HostTests.java](../tests/dev/hkgvav/probe/HostTests.java))**: `testV0522Regressions()` 추가.

---

## v0.5.21 — 다중 차량 CAN 생존성 자동 감지(CN7 대응) & 가이드 CAN 학습 모드

- **양방향 다중 프로파일 생존성 자동 감지 ([CanSignals.java](../vav-probe/src/dev/hkgvav/probe/CanSignals.java) + [VehicleProfile.java](../vav-probe/src/dev/hkgvav/probe/VehicleProfile.java) + [CanProfileStore.java](../vav-probe/src/dev/hkgvav/probe/CanProfileStore.java))**:
  - 기존 단방향(`NIRO_EV → IKPE2`) 이상값 감지에서 놓치던 **완전 `0x00` 채널(`nz=0`)** 패턴(이슈 #4 아반떼 CN7 `tcc897x`의 `0x29`/`0x46` 무응답 + `0x6E`/`0x53`/`0x5E` 활성 버스)을 감지하도록 개선했습니다 (`whlZeroStreak >= 10 && sasZeroStreak >= 10` + 후보 `whlLiveOk >= 3`, `sasLiveOk >= 3`, `frameChanged >= 2`).
  - `DE22EV` / `IKPE2` / 저장된 `learned` 프로파일 간 양방향 자동 전환 및 `auto_can_profile.json` 영속화를 지원하며, 실제 CN7 `hscan.bin` 리플레이(`912`패킷, `bad=0`)에서 `de22ev → ikpe2` 전환 및 `WHL 0x6E` / `SAS 0x53` / `GEAR 0x5E (0,5,6,7,14)` 디코딩을 확인했습니다.
- **신규 차종용 10단계 가이드 CAN 학습 모드 ([CanLearner.java](../vav-probe/src/dev/hkgvav/probe/CanLearner.java) + [HscanTelemetry.java](../vav-probe/src/dev/hkgvav/probe/HscanTelemetry.java) + [RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java))**:
  - 정차 단계(`P→R→N→D→P` 변속으로 `fnGear`·`byte`·`bitShift`·`P/R/N/D` 코드 탐색, 핸들 `정중앙→좌→우`로 `fnSas11`·`sasSign` 극성 탐색) → 저속 이동 단계(전진·후진 2~3m 후 정지로 `fnWhlSpd11` 탐색) 순으로 미지 `hscan_mux` 맵을 자동 추출·저장합니다.
  - 학습 중 후진(`R`) 카메라 화면으로 전환되어도 상단 플로팅 배너(`ReadyBanner`) 안내가 유지되도록 `dismiss()` 가드를 적용했으며, 콜드 부팅 시 잔류 `can_learn_mode=true`로는 자동 시작되지 않고 새 `OFF→ON` 전환에서만 시작됩니다.
- **대시보드 설정 2종 추가 (`24 → 26`개) & 안전 주의 팝업 ([settings.json](../vav-probe/settings.json) + [DashboardModel.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardModel.java) + [DashboardActivity.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardActivity.java))**:
  - `can_profile_mode`(기본 `auto`: 자동 / DE22EV / IKPE2 / 학습값) 및 `can_learn_mode`(기본 `false`) 추가, 좌측 상태 레일에 `CAN 프로파일` 카드 추가.
  - `CAN 학습 모드` 시작 전 **전·후진 2~3m 이상 이동 가능한 안전 평지 주의 팝업**을 먼저 표시하고, 완료(`DONE`) 시 자동으로 `can_learn_mode=false`, `can_profile_mode=learned`로 저장합니다.
  - `HostTests`: `DashboardModel parity (26/26)`, `multi-profile auto-detect & CanLearner` (CN7 dead-zero, 역방향 복구, 정적 오탐 방지, 수동 고정, 미지 3차종 `SAS` 반전·커스텀 기어 코드 학습, JSON 왕복) 추가.

---

## v0.5.20 — `VAVBG_FS` 셰이더 변수 중복(`sD2`) 핫픽스 & 호스트 GLSL 정적 검증 추가

- **Mali-400 `VAVBG_FS` 컴파일 오류 수정 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](../tools/cal_studio.py))**:
  - `v0.5.19`의 `FS_VAV_BG` 2링 대각 보간 블록에서 이미 선언된 하단 샘플 `sD2`와 이름이 겹쳐 `Shader compile failed (VAVBG_FS): S0024: Symbol 'sD2' redeclared`가 발생해 안전 폴백(순정 후방 화면만 출력)으로 전환되던 문제를 `sP1`/`sQ1`/`sP2`/`sQ2`로 변경해 수정했습니다 (`FS_REPLAY_BG` 동일 반영).
- **호스트 단위 테스트 GLSL 셰이더 정적 검증 추가 ([HostTests.java](../tests/dev/hkgvav/probe/HostTests.java))**:
  - `testGlslShaderSanity()`를 추가해 빌드 시마다 `VavGlRenderer`의 모든 `VS_*`/`FS_*` 셰이더에서 동일 스코프 내 지역 변수 중복 선언, 중괄호 균형, 진입점(`void main`)을 자동 검증합니다.
- **실차 `v0.5.19` 텔레메트리 검증 요약 (`DE22EV` `probe_boot.log` · `probe_report.txt`)**:
  - **2단계 USB 동기화 확인**: `vav_rec saved` 이후 `waitMs=2473 ms`(약 `2.5초`) 내 `usb_synced` 완료 확인 (`v0.5.15~18` `~7~10s` 대비 단축).
  - **`IPgsService` 전수 덤프(`DE22EV`) 확정**: `CameraType = 0: CVBS direct`, `RvmGuideLineState = 0x00 : Not used`, `getRvmGuideLineState=0`, `isSupportDynamicGuideLine=false`로 확인되어 `requestGuideLineState(1)` 이후에도 `after=0`을 반환하므로, 니로 EV (`DE22EV`)에서는 셰이더 기반 마스킹·내부 절단틈 보간(`FS_VAV_BG`)이 정식 경로임을 최종 확정했습니다.
- **임시 `hide_pgs_test` 테스트 옵션 완전 제거 ([settings.json](../vav-probe/settings.json) + [DashboardModel.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardModel.java) + [RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java) + [SystemInspector.java](../vav-probe/src/dev/hkgvav/probe/SystemInspector.java) + [ProbeSession.java](../vav-probe/src/dev/hkgvav/probe/ProbeSession.java))**:
  - 실차 검증이 끝난 임시 `순정 가이드라인 원천 OFF 테스트` 토글과 `IPgsService` 덤프/요청 헬퍼(`queryRvmGuideLineState`, `requestRvmGuideLineState`, `dumpPgsApiSummary`)를 완전히 제거했습니다 (대시보드 `24`개 설정으로 복귀).

---

## v0.5.19 — USB 실제 저장 검증 2단계 배너·MP4 우선 동기화 & PGS 가이드선 잘림·잔상 제거

- **PGS 주차 가이드선 드롭섀도 차단 & BEV 내부 절단틈 보간 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [cal_studio.py](../tools/cal_studio.py))**:
  - **PGS·어두운 그림자 유입 차단 (`FS_FUSE` / `FS_WEDGE`)**: `isRB`·`isYL` 경계와 포화 황색 판별(`warmSat`), `ySolid`(`2.4x`) 판정을 정밀화하고, 어두운 드롭섀도 차단 임계값(`< 0.20` → `< 0.36`) 및 무간격 8-tap 검사(`1.55x * uSteps`)를 적용해 Z-Lock 키프레임에 검은/노란 가이드선 찌꺼기가 각인되지 않도록 했습니다 (`FS_WEDGE` 8-tap + `uInpaint` 밝은 바닥 우선 평균 적용).
  - **BEV 내부 슬릿 보간 (`FS_VAV_BG`)**: 모자이크 FBO(`wSample.a < 0.22`)의 빈 픽셀 중 4-tap 조기 탈출(`nearA >= 0.15`)을 통과한 내부 절단틈에 한해 좌우·상하·대각 대칭 쌍(`a > 0.20`)으로 빈 틈을 이어 붙여, 정상 바닥(`95%+`) 부하 없이 모자이크 외곽·정차 부근 가이드선 잘림을 메웁니다.
  - **순정 가이드라인 원천 OFF 시험 토글 (`hide_pgs_test`, 기본 `false`, [SystemInspector.java](../vav-probe/src/dev/hkgvav/probe/SystemInspector.java) + [RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java) + [DashboardModel.java](../vav-probe/app/java/dev/hkgvav/dashboard/DashboardModel.java))**: 대시보드 `진단 · 고급`에서 활성화하면 후진 진입 시 `IPgsService` 전체 메서드·서비스 목록을 `probe_boot.log`/`probe_report.txt`에 덤프하고 `requestGuideLineState(1)` 원천 OFF를 시험 요청하며, 후진 종료 시 원래 상태로 자동 복구합니다.
- **MP4 우선 고속 USB 동기화 & post-`sync` 완료 마커 ([sync-probe.sh](../vav-probe/bin/sync-probe.sh))**:
  - 폴링 주기를 `5s → 2s`(스테일 가드 `60 * 2s = 120s`)로 단축하고, USB 연결 상태(`.usb_state` = `ready` / `none`)를 상태 변경 시에만 원자적으로 기록해 불필요한 플래시 쓰기 없이 USB 유무를 즉시 판별합니다.
  - USB가 연결되면 느린 `session-*`(`logcat`/`dmesg`/`copy_tree`) 덤프보다 **`recordings/*.mp4` 복사 + `sync`를 먼저 수행**해 `1~3초` 내 USB 플러시를 끝낸 뒤 `.usb_sync_done` 마커를 기록하며, `DID_SESSION=1`일 때 루프 끝에서 한 번 더 `sync_recordings`를 호출해 `.part -> .mp4` 전환 레이스를 방지합니다.
- **2단계 USB 검증 녹화 배너 & 배지 ([RecordingPolicy.java](../vav-probe/src/dev/hkgvav/probe/RecordingPolicy.java) + [VavVideoRecorder.java](../vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java) + [VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [RearCameraHooks.java](../vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java) + [ProbeSession.java](../vav-probe/src/dev/hkgvav/probe/ProbeSession.java))**:
  - 내부 `.mp4` 저장 직후에는 황색 배너 `내부 저장 완료 (용량 · 시간) · USB 복사중...`(`REC_STATE_SAVED`)을 띄우고, 백그라운드 워처(`vav-usb-sync-watch`)가 `.usb_sync_done`에 해당 파일명이 기록됨을 확인한 뒤에야 녹색 배너 **`USB 저장 완료 · 분리 가능 (용량 · 시간)`**(`REC_STATE_USB_SAVED`)으로 전환해 조기 USB 분리로 인한 영상 누락을 방지합니다.
  - USB가 연결되지 않은 상태(`.usb_state=none`)에서는 대기 없이 `내부 저장 완료 (...) · USB 미연결`을 표시하며, 재후진 진입 시 세대 카운터(`USB_WATCH_GEN`)로 이전 감시 스레드를 즉시 취소합니다.

---

## v0.5.18 — 간헐적 끊김·야간 부하·GC 멈춤 개선 & 실시간 녹화 상태(`녹화중`·`저장중`·`저장 완료`) 표시

- **2단계 비동기 녹화 FBO/리드백 파이프라인 ([VavGlEngine.java](../vav-probe/src/dev/hkgvav/probe/VavGlEngine.java) + [VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [VavVideoRecorder.java](../vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java))**:
  - USB 녹화 중 화면 표시 직후 동기식 `glReadPixels()` 호출이 Mali-400 파이프라인 전체를 멈추는 현상을 없애기 위해, FBO 렌더(`drawEncoderFrameToFbo`)와 픽셀 리드백(`readbackEncoderFbo`)을 분리하고 스킵되는 홀수 필드 유휴 시간(또는 다음 프레임 전)에 `non-fuse` 프레임 우선(`isOverdue` 시 퓨즈 프레임 허용)으로 리드백을 분산했습니다.
- **야간 `FS_WEDGE` OES 텍스처 조회 절감 & HUD 핑퐁 더블 버퍼 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java))**:
  - 매 30fps 프레임마다 실행되던 `FS_WEDGE`의 어두운 픽셀 4-tap 다크 헤일로 검사 분기를 제거해 야간 바닥 OES 조회를 절반으로 줄이고, `FS_FUSE`(키프레임 전용)의 다크 헤일로 임계값을 `< 0.26` → `< 0.20`으로 조였습니다.
  - HUD 배지 텍스처를 2장 핑퐁 더블 버퍼(`texHudIds[2]`)로 교체하고 갱신 주기를 `250 ms` → `500 ms`로 늘려 `texSubImage2D` GPU 동기 스톨을 제거했습니다.
- **제로-할당 `telemetry.csv` & HUD 포매팅 ([ProbeSession.java](../vav-probe/src/dev/hkgvav/probe/ProbeSession.java))**:
  - `debug_logging=true` 주행 시 초당 수십~수백 회 호출되던 `String.format` / `getBytes()` 힙 할당을 재사용 `StringBuilder`(`csvSb`, `hudSb`) 및 `csvByteBuf`로 교체해 `70~150 ms` Dalvik Stop-The-World GC 멈춤을 제거했습니다.
- **`FramePacer` 벽시계 기반 더블 드롭 방지 & 적응 완화 ([FramePacer.java](../vav-probe/src/dev/hkgvav/probe/FramePacer.java))**:
  - GL/GC 지터로 인해 `>= 38 ms` 경과 후 지연 도착한 홀수 필드가 연쇄 스킵되어 `67~83 ms` 더블 드롭이 발생하지 않도록 벽시계 스톨 복구(`shouldRenderTimestamp(tsNs, wallNowNs)`)를 추가하고, 주기 적응 스텝을 `err >> 2` → `err >> 3`으로 완화해 `RESYNC_GAP_NS` 초과 시 `pairPeriodNs`를 `33.33 ms`로 초기화합니다.
- **실시간 녹화 상태(`녹화중` · `저장중` · `저장 완료`) 배지 & 종료 배너 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [ReadyBanner.java](../vav-probe/src/dev/hkgvav/probe/ReadyBanner.java) + [VavVideoRecorder.java](../vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java) + [ProbeSession.java](../vav-probe/src/dev/hkgvav/probe/ProbeSession.java) + [RecordingPolicy.java](../vav-probe/src/dev/hkgvav/probe/RecordingPolicy.java))**:
  - 후진 중 좌측 카메라 화면 우상단에 핑퐁 더블 버퍼 기반 인-GL 상태 배지(`녹화중 MM:SS` 빨간 점멸 → `녹화 종료 · 저장중...` → `저장 완료`)를 표시합니다 (`forEncoder` 패스 제외로 저장 `.mp4`에는 미혼입).
  - 후진 종료/녹화 정지 직후에는 [ReadyBanner.java](../vav-probe/src/dev/hkgvav/probe/ReadyBanner.java) 상단 오버레이를 상태별 색상(황색 `녹화 종료 · 저장중...`, 녹색 `녹화 저장 완료 (용량 · 시간)`, 회색 `짧은 구간 미저장`, 적색 `실패`)으로 자동 표시·해제합니다.

---

## v0.5.17 — DE22EV 6-제약 광학 재보정 · ABS `1/t` 꼬리 컷 · ES 2.0 Quality-Gated Z-Lock · PGS 검은 테두리 차단 · USB 무빌드 보정(`cal_override.json`) & Cal Studio

- **DE22EV 6-제약 광학 재보정 ([VavCalibration.java](../vav-probe/src/dev/hkgvav/probe/VavCalibration.java))**:
  - `FX=436.2100`, `FY=346.2000`, `K1=0.1339`, `K2=0.0685`, `PITCH_DEG=41.4400`, `YAW_DEG=1.7000`, `CAM_Z=0.9600`, `CAM_X=-0.7600`으로 갱신해 원거리 10~12% 축소, `83°` 전단 왜곡, 상단 주차선 대각선 기울기 및 직진 후진 드리프트를 교정했습니다.
- **ABS 60-tooth `1/t` 타임아웃 꼬리 컷 & 정차 데드존 ([OdometryTracker.java](../vav-probe/src/dev/hkgvav/probe/OdometryTracker.java) + [VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java))**:
  - `0.20 km/h` 미만 저속 데드존에 더해 감속 중 `0.75 km/h` 미만 구간에서 ABS 60-tooth `1/t` 타임아웃 꼬리(`dt/Δ(1/v) < 0.085 m`)를 감지해 속도와 `pose.speedKph`를 `0`으로 절단하고, 정차 중 키프레임 FBO 덧그리기를 차단해 전·후진 전환 직전 밀림/이중선을 없앴습니다.
- **OpenGL ES 2.0 Quality-Gated Z-Lock & PGS 8방향·검은 테두리 차단 ([VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java) + [VavMesh.java](../vav-probe/src/dev/hkgvav/probe/VavMesh.java))**:
  - `DEPTH_DECAY_PER_M` 및 `R` 기어 깊이 초기화를 제거하고 정점 품질 깊이(`aMeta.z`, `0.05..0.95`) 기반 Z-Lock과 `D` 기어 `DST_OVER`(`depthBias=+0.25`, `uPremulOut`) 블렌딩을 적용했습니다 (`FUSE_MAX_ALPHA=0.74`, `dBeh=0.20~1.75 m`, `|y|≤1.65 m`, 키프레임 간격 `0.09 m / 1.5°`).
  - `FS_FUSE`·`FS_WEDGE`의 PGS 감지를 8방향으로 확장하고 순정 가이드선 인접 검은 드롭섀도(`max(rgb) < 0.26`) 마스킹을 추가해 검은 사선 띠 잔상을 제거했습니다.
- **USB 무빌드 캘리브레이션 오버라이드 & PC 웹 캘리브레이션 스튜디오 ([CalibrationOverride.java](../vav-probe/src/dev/hkgvav/probe/CalibrationOverride.java) + [VehicleProfile.java](../vav-probe/src/dev/hkgvav/probe/VehicleProfile.java) + [sync-probe.sh](../vav-probe/bin/sync-probe.sh) + [tools/cal_studio.py](../tools/cal_studio.py))**:
  - `USB:\VAV_PROBE\cal_override.json`(초기화 `cal_override.reset`) 자동 동기화·검증 로더와 PC WebGL2 60fps 캘리브레이션 스튜디오(`tools/cal_studio.py`, 10-DOF 자동 보정, V2 폐루프/ABS 컷 리플레이, 스튜디오 전용 `2048` FBO·Catmull-Rom·CAS 화질보간)를 추가했습니다.

---

## v0.5.16 — G70 (`tcc803x`) 자동 `1280x720` · USB 녹화 `-27` 완화/보존 · G70 초기 광학 프로파일 & `uCamX`

- **`tcc803x` `preview_size=default`("자동") `1280x720` 명시 해결 ([VavCalibration.java](../vav-probe/src/dev/hkgvav/probe/VavCalibration.java))**:
  - `tcc803x` HAL의 비설정 기본값(`720x480` `fmt=20`)이 YUV422 stride 가로줄 깨짐을 유발함을 실차 로그·스크린샷으로 확인해 `tcc803` 보드에서 `default`가 `1280x720`으로 해석되도록 수정했습니다 (`tcc897x`는 `720x480` 유지).
- **USB `.mp4` 녹화 `SoftAVCEncoder -27` 완화 및 유효 클립 보존 ([RecordingPolicy.java](../vav-probe/src/dev/hkgvav/probe/RecordingPolicy.java) + [VavVideoRecorder.java](../vav-probe/src/dev/hkgvav/probe/VavVideoRecorder.java))**:
  - KitKat `SoftAVCEncoder` 출력 버퍼 초과(`encoderStatus = -27`)를 억제하기 위해 SW 비트레이트를 하향(`900 → 550 kbps`, 폴백 `800 → 500`, 안전 `500 → 360`, 최소 `400 → 280 kbps`)하고, `muxer.stop()`이 정상 완료되어 재생 가능한 `.mp4` 클립은 중간 코덱 오류 시에도 폐기하지 않고 보존합니다(`partial=true err=...` 로그 병기).
- **제네시스 G70 (`IKPE2`) 초기 카메라 광학 프로파일 & 셰이더 `uCamX` 분리 ([VehicleProfile.java](../vav-probe/src/dev/hkgvav/probe/VehicleProfile.java) + [VavMesh.java](../vav-probe/src/dev/hkgvav/probe/VavMesh.java) + [VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java))**:
  - `VS_FUSE`·`VS_WEDGE`의 하드코딩 `-0.8662`를 `uniform float uCamX`로 치환하고, `VehicleProfile`별 광학 상수(`fx`, `fy`, `k1`, `k2`, `cx`, `cy`, `pitchDeg`, `rollDeg`, `yawDeg`, `camZ`, `camX`, `minVPx`) 및 `(VehicleProfile, pitchOffsetDeg)` 메시 캐시를 도입해 G70 초기 광학 프로파일(`pitch=16.0°`, `camZ=0.680 m`, `camX=-1.055 m`, `minVPx=340`)을 적용했습니다(`NIRO_EV` 프로젝션은 100% 동일 유지).

---

## v0.5.15 — 제네시스 G70 (`IKPE2` / `tcc803x`) 정식 CAN · 차량 제원 프로파일 & 런타임 자동 감지

- **다차종 CAN 매핑 & 차량 제원 프로파일 구조 도입 (`VehicleProfile` + `SystemInspector` + `CanSignals`)**:
  - 제보자 실차(`IKPE2` / `tcc803x`, `2,183`개 HSCAN 패킷·`5`개 주행 세션) 전수 분석으로 제네시스 G70 HSCAN 매핑을 정식 확정·탑재했습니다.
    - `0x6E` (`WHL_SPD11`, 4륜 14bit LE × `0.03125 km/h`, `2,183`건 이상치 `0`)
    - `0x53` (`SAS11`, 16bit signed LE × `0.1°`, `b[2]*4`, `-446.4° ~ +445.6°`, `SAS_Stat=0x07`)
    - `0x5E` (`GEAR`, `b[1] & 0x0F`, `0=P / 5=D / 6=N / 7=R` 동일 코드표)
  - G70 공식 차량 제원(`wheelbase=2.835m`, `track=1.596m`, `rearTrack=1.604m`, `rearOverhang=1.045m`, `frontOverhang=0.805m`, `widthMirrors=2.050m`, 기준 조향비 `12.8`)을 분리해 [OdometryTracker.java](../vav-probe/src/dev/hkgvav/probe/OdometryTracker.java), [OnlineSteerCalibrator.java](../vav-probe/src/dev/hkgvav/probe/OnlineSteerCalibrator.java), [VavGlRenderer.java](../vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java)의 아커만 적분·조향비 학습·차량/궤적 오버레이가 차종별로 동작합니다(기존 니로 EV `DE22EV` 동작 100% 동일 유지).
- **부팅 프로파일 자동 선택 + 제로-할당 런타임 HSCAN 자동 감지 폴백 (`CanSignals` + `HscanTelemetry` + `RearCameraHooks` + `ProbeSession`)**:
  - 부팅 시 `ro.build.product` / `ro.board.platform` 기반으로 `DE22EV` 또는 `IKPE2` 프로파일을 자동 선택하며, `NIRO_EV`에서 `0x29` 이상치 3회 + `0x6E`/`0x53` 정상 패킷 3회 감지 시 `IKPE2`로 즉시 전환(프로파일 전환 시 오도메트리·자동 조향비·`HscanTelemetry` 기어 워처 동시 동기화, `telemetry.csv`에는 실제 와이어 `fn` 기록).

---

## v0.5.14 — 피치·요·4륜 아커만 보정 · 롤링 변속 고스팅 완화 · 타 차종 CAN/`tcc803x` 안전장치

- **`system_server` 무접촉 조기 `CameraService` 기동 및 핸드오버 폴링 (`RearCameraHooks` + `SystemInspector`)**:
  - `system_server` 훅 없이 `rearcamera` 프로세스 내부에서 `sys.boot_completed=1` 및 `IPgsService` 등록 확인 시 `CameraService` 조기 기동을 최대 `2`회 시도하고, `500 ms` 간격 핸드오버 폴링(최대 `140`회)과 `up=<uptimeMs>` 부팅 타임라인 로그를 기록합니다.
- **4륜 아커만 정확해 · `auto_cal.txt` `v=2` 마이그레이션 (`VavCalibration` + `OnlineSteerCalibrator` + `OdometryTracker`)**:
  - 전/후륜 속도비 기반 4륜 아커만 정확해(`solveAckermannSteerDeg`, 유효 후륜 윤거 `EFFECTIVE_REAR_TRACK_M = 1.515`)를 도입하고, `auto_cal.txt` `v=1 → v=2` 마이그레이션 시 편향된 기존 조향비를 초기화(조향 영점 `sas_offset_deg`는 유지)합니다.
  - 브레이킹 직전 저속(`1.50 kph` 게이트) 왜곡 배제 및 Huber 클램프 EMA(`RATIO_ALPHA_FLOOR = 0.005`)로 실차 `sr=13.27` 수렴을 확인했습니다.
- **카메라 피치/요 트림 확장 및 기본값 교정 (`VavMesh` + `VavGlRenderer` + `DashboardModel`)**:
  - 동적 피치 트림(`pitch_offset_deg`: `-2.0° ~ +3.0°`, 기본 `+2.0°`)을 추가하고 요 트림 기본값을 `-2.0°`(`-2.5°`/`-1.5°` 단계 추가, 대시보드 `24`개 전체 설정 동기화)로 교정해 실차 사다리꼴 왜곡을 해소(`2.47 m → 2.48 m → 2.50 m`)했습니다.
- **`R ↔ D` 롤링 변속 이중선(고스팅) 완화 (`OdometryTracker` + `VavGlRenderer`)**:
  - 방향 전환 불확실 구간(`directionUncertain`)과 반전 완료 직후 `2`프레임 동안 월드 FBO 퓨징을 일시 정지하고, 반전 시 색상은 보존한 채 `GL_DEPTH_BUFFER_BIT`만 초기화하며 `FUSE_MAX_ALPHA = 0.98`, `DEPTH_DECAY_PER_M = 0.065`를 적용해 잔상 겹침을 억제합니다.
- **타 차종(`IKPE2` / `tcc803x`) 안전장치 및 호환성 강화 (`OdometryTracker` + `VavGlRenderer` + `ProbeSession` + `SystemInspector` + `RearCameraHooks`)**:
  - `WHL_SPD11` 물리 타당성 검증기(`isWheelSamplePlausible()`, `0~260 km/h` 및 좌우·전후륜 비대칭 체크)를 추가해 연속 `3`회(`CAN_INCOMPAT_THRESHOLD`) 이상 이상치 감지 시 오도메트리·자동 학습·`gear-R preopen`·월드 FBO 퓨징을 즉시 정지하고 HUD에 황색 경고(`CAN UNSUPPORTED (WHL ERR)`)를 표시합니다.
  - `preview_size` 기본값을 `default`로 변경해 `tcc897x`(니로 EV)는 `720x480`을 유지하고, `tcc803x` 등 HD 카메라 플랫폼은 HAL 네이티브 기본값(`1280x720`)을 보존합니다.
  - `tcc803x` 펌웨어에서 발생하던 `RearCamera$Size.width` · `RearCamera.getNumberOfCameras()` · `RearCamera.setPreviewTexture()` `IllegalAccessError`를 리플렉션/`flatten()` 폴백으로 해결했습니다 (`HostTests` **8,175 checks** 통과).

---

## v0.5.12 — `earlycamera` 핸드오버 보호 게이트 · Mali `BufferQueue` 데드락 해소 · 차량 설정 대시보드 앱

- **콜드부팅 `IPgsService` 핸드오버 보호 및 핸드오버 직후 `Camera(0)` 1회 예열 (`SystemInspector` + `RearCameraHooks` + `sync-probe.sh`)**:
  - 실차 테스트(`I:\VAV_PROBE`)에서 `BOOT_COMPLETED` 이전 `am startservice CameraService` 조기 기동이 `CM_UnloadBinary`(`~62.6s`)를 앞당기지 못하고, Cortex-M4 `earlycamera` 활성 중 `RearCamera`/`Camera(0)` 프리워밍과 `gear_r_preopen`이 `DDI_I2C_Write() CM4 is running. Ignore sensor I2C` 충돌 및 순정 화면 덮어쓰기를 유발하는 것을 확인해 `sync-probe.sh` 조기 기동을 제거했습니다.
  - `SystemInspector.queryHandoverCompleted()`(`IPgsService.isHandoverCompleted()` / `getHandoverStatus()`)로 핸드오버 완료 전까지 `coldBoot prewarm`(2초 간격 재확인)과 `gear_r_preopen`을 대기시켜 콜드부팅 직후 순정 `earlycamera`를 100% 보호합니다.
  - `RearCamera.disableCMControl()`(`CM_UnloadBinary`) 완료 시점 `afterHookedMethod`에서 `150 ms` 후 비후진 상태일 때 `RearCamera.open()` 파라미터 캐시 업그레이드 + `Camera.open(0)` → `getParameters()` → `release()` 1회 워밍(`postHandover`)을 수행해 첫 Android 후진 `cam0OpenOk` 지연을 해소합니다.
- **Mali-400 Pbuffer `BufferQueue` 데드락 해소 및 정체 워치독 (`VavGlEngine` + `VavGlRenderer` + `VavLiveGlBridge`)**:
  - 실차 로그 21개 세션에서 `vav_gl_first_frame`이 `vav_overlay_added`보다 먼저 도착하면 KitKat Mali-400 Pbuffer 경로에서 `BufferQueue`가 가득 차 `1`프레임 정지(`render_frames=1`, `VIDIOC_DQBUF`/버퍼 미회수)가 발생함을 규명했습니다.
  - `open.before_bypass`도 즉시 오버레이 `SurfaceView`를 생성(`attachOverlayNow=true`)하고, `Camera(0).startPreview()` 직전에 `VavGlEngine.awaitWindowSurfaceReady(myGen, 1200ms)`로 윈도우 EGL 서피스 준비를 선행 보장(`stop()` 시 `cancelSessionWait()` 즉시 해제)하며, `20`프레임 미만 정체(`>= 1.2s`) 감지 시 YUY2 재시도 후 순정 복귀를 자동 수행합니다.
- **주차 전용 자동 조향비 학습 정교화 (`OnlineSteerCalibrator`)**:
  - 시내 `D`단 코너링(`8~14 km/h`, `|SAS| < 180°`)이 조향비를 `13.99`까지 끌어올리던 드리프트를 차단하기 위해 비율 학습 조건을 `<= 6.5 km/h`, `|sasCorr| >= 180.0°`(전체 샘플 4륜 Ackermann 융합 활성)로 좁혔습니다.
- **부팅 준비 완료 알림 배너 (`ReadyBanner` + `show_ready_notice`, 기본 `true`)**:
  - 부팅 후 `earlycamera` 핸드오버 및 HAL 예열이 완료되면 비후진 시점에 화면 상단 중앙(`2045` 오버레이)에 `어라운드뷰 준비 완료` 배너를 `3.0초`간 표시하고 자동 제거합니다(`R`단 진입 시 즉시 숨김).
- **차량 내 설정 대시보드 앱 번들 (`VavDashboard.apk` · `mod.json` `provides.launcher` / `star_key`)**:
  - KitKat API 19 순정 테마 기반 `1920x720` 가로 터치 대시보드 앱(`어라운드뷰 설정`)과 Gen5W 스타일 `99x99` 런처 아이콘 4종을 패키징했습니다.
  - 전체 `23`개 설정을 **핵심 · 보정 / 화면 · 녹화 / 진단 · 고급** 3개 탭으로 정리해 원터치 토글 · `[-]`/`[+]` 스텝퍼 · 세그먼트 버튼 · 기본값 복원 · `auto_cal.txt` 상태 표시를 제공하며 `HmgApi.saveSettings()`로 재부팅 없이 즉시 적용됩니다.

### `v0.5.12` 실차 검증 요약 (`15`세션 · `10`개 녹화)

- **안정성 · 녹화**: `open.before_bypass` 경로 Mali 데드락 `4/4` 해소(`drops=0`, `17.5~27.2 fps`), USB `.mp4`(`512x192@10fps`) `10/10` 저장 성공(주차 중 `26.0~27.2 fps`, `rToRend 480~560 ms`, `#09` `0frames_350ms` 재시도 `1.38s` 자동 복구), `readyBanner` 및 `VavDashboard.apk` 실시간 저장 정상 동작 확인.
- **조향비 · 요 트림 · 후륜 휠속도 튜닝**: `4`륜 `vf/vr` 역산 실제 조향비 `13.28 ≈ 13.30`(직진 `vf/vr = 1.0000`) 대비 후륜 차속 기반 역산은 `13.60~13.95`로 회전율을 `4~5%` 작게 계측하며, 정지 요 트림 `-3.0°`(`#07`)에서 뒤쪽 가로선 기울기가 `+2.20° -> +0.50°`로 개선되고 `#09`(`sr=13.30 수동`, `yawOff=-3.0°`, `wDiff=45%`)가 종합 최고 품질을 기록했습니다 ([상세 분석](simulation.md)).

### `v0.5.11` 실차 콜드부팅 계측 요약

| 항목 | 이전 콜드부팅 (`v0.5.9~10` 첫 세션) | `v0.5.11` 첫 세션 (`-001`) | `v0.5.11` 후속 세션 (`-002`) |
|---|---|---|---|
| `rToRend` (기어 `R` → 첫 화면) | `3,075 ms` | **`1,146 ms`** (`openToRend = -684 ms`) | **`434 ms`** |
| `cam0OpenOk` (HAL 오픈 지연) | `~2,600 ms+` | `798 ms` (`v0.5.12`에서 개선 대상) | **`145 ms`** |
| 초기 검은 PGS 사선 (`uInpaint`) | 잔상 발생 | — | **깨끗이 제거됨** |

---

## v0.5.11 — 콜드부팅 첫 후진 가속 · 4륜 조향비 학습 보정 · 정차 초기 웨지 보간

- **콜드부팅 직후 첫 후진 진입 가속 (`RearCameraHooks` + `VavLiveGlBridge` + `settings.json`)**:
  - 부팅 완료 `1.2초` 뒤 기어가 `R`이 아닐 때 `VavLiveGlBridge.runWithCameraHwGuard()`로 카메라 HAL 직렬화 가드를 걸어 `RearCamera.open()` → `getParameters()` 캐시 → `release()`를 백그라운드로 딱 1회 선행 워밍하고, `P`/`R` 등으로 HAL 오픈이 건너뛰어질 경우에도 `sun.misc.Unsafe` + `RearCamera.Parameters` 리플렉션 껍데기를 자동 구성해 첫 후진에서도 `gear_r_preopen` 및 `open.before_bypass`가 즉시 동작하도록 개선했습니다 (`cold_boot_prewarm`, 기본 `true`).
  - `HscanTelemetry` `onGearChanged`에서 부팅 시 이미 기어가 `R`인 경우(`prevGear < 0 && newGear == 7`)에도 `scheduleGearRPreOpen()`이 동작하도록 `prevGear >= 0` 제한을 제거했습니다.
- **4륜 Ackermann 자동 조향비 학습 보정 및 중복 저장 제거 (`OnlineSteerCalibrator`)**:
  - 저속 풀락 구간(`|sasCorr| >= 240°`, `sasSpd <= 20`) 최저 차속 기준을 `1.05 kph`로 낮추고, `|sasCorr| >= 180°` 이상에서 전/후륜 속도비(`acos(v_rear / v_front)`)를 후륜 휠속도 차와 50:50 융합(게이트 `0.75..1.30`)하고 `sasSpd` 상한을 `25`로 강화해 `+2%` 상향 편향을 제거했습니다.
  - `saveToFile()` 내부에서 `modSeq == savedSeq`를 재확인해 `stopPreview()`·`release()` 연속 호출 시 `auto_cal.txt` 중복 저장·로그를 제거했습니다.
- **정차 초기 라이브 웨지 PGS 보간 (`VavGlRenderer`)**:
  - `FS_WEDGE`에 `uInpaint` 유니폼을 추가해 출발 직전(`cumDistM < 0.30 m`) FBO가 비어 있을 때만 PGS 가이드라인 픽셀을 주변 비-PGS 4방향 평균으로 보간해 초기 검은 사선 공백을 채웁니다.

---

## v0.5.10 — 선회 정합 보정 · 현장 튜닝 노브 · 자동 조향비·영점 학습

- **선회 회전각 · 후륜 휠속도 차 상보 융합 (`VavCalibration` + `OdometryTracker`)**:
  - `STEER_RATIO`를 `14.5` -> 니로 EV(DE 2019~2022) 공식 제원 **`13.3`**으로 교정하고 `REAR_TRACK_M = 1.580`을 추가했습니다.
  - `vKph >= 1.2`, `|omegaSas| >= 0.04`, 동일 부호, 비율 `0.65~1.45` 게이트를 만족하는 선회 구간에서 후륜 좌/우 휠속도 차(`(whlRr - whlRl) / REAR_TRACK_M`)를 상보 융합(기본 최대 `45%`)해 선회 과소 회전과 조향비 차이를 줄였습니다.
- **최신성 깊이 모듈레이션 · 가이드라인 그림자 억제 · 라이브 웨지 완화 (`VavGlRenderer` + `VavMesh`)**:
  - `VS_FUSE`에 `uDepthBias`(`0.50 - 0.035 * relDist`, `0.05` 미만 시 depth 버퍼만 재초기화)를 도입해 근거리 화질 우선은 유지하면서 영구 깊이 잠금으로 인한 주차선 계단 단차를 방지합니다.
  - `uSteps`를 `4.2/720`, `2.3/240` (`ySolid` `1.8x`)로 넓혀 차량 양옆(`y ≈ ±0.95 m`) PGS 가이드라인 그림자 이음새를 억제하고, `WedgeMesh` 페더링(`dBeh 0.18~0.90 m`, `alpha=0.68`)과 키프레임 임계값(`0.05 m / 0.9°`)을 다듬었습니다.
- **상시 백그라운드 자동 조향비 · 영점 학습 (`OnlineSteerCalibrator` + `HscanTelemetry` + `RearCameraHooks`)**:
  - 상시 연결된 `sharedHscan` 백그라운드 리스너가 `D`단 직진 주행(`6~90 km/h`, `|SAS| <= 12°`)에서 `SAS11` 영점 오프셋을, 저속 주차 선회(`1.8~14.0 km/h`, `|SAS| >= 90°`)에서 실효 조향비(`11.0~16.0`)를 자동 학습해 `/data/hmgapi/public/vav_probe/auto_cal.txt`에 영구 저장·복원합니다.
- **차량 내 즉시 조절 가능한 튜닝 노브 4종 (`settings.json` + HUD `SR:` 배지)**:
  - `steer_ratio` (`auto` / `12.5~14.5`), `sas_zero_cal` (`true`/`false`), `wheel_diff_weight` (`0/25/45/70%`), `yaw_offset_deg` (`-3.0~+3.0°`, `VS_FUSE`/`VS_WEDGE` `uCamYawCS` 회전 및 `drawAckermannArcs()` 연동)을 추가했습니다.

### 실차 검증 (`v0.5.9` -> `v0.5.10`, 동일 90° 주차면 + USB 녹화)

| 항목 | `v0.5.9` | `v0.5.10` |
|---|---|---|
| 90° 선회 누적 회전각 | `-80.15°` (`~15°` 틀어짐) | **`-88.79°`** (통로·주차선 직각 정합) |
| 측면 단차 · PGS 그림자 흉터 | `~16 cm` 단차 / 검은 줄 잔상 | **제거 (일직선 정렬)** |
| 자동 조향비 학습 | — | **`sr=13.32 (n=183) -> 13.55 (n=262)`** |
| 기어 `R` -> 첫 화면 (`rToRend`) | `652 ms` (녹화 OFF) | **`386 ms`** (녹화 ON, `openToRend=-673 ms`) |
| 렌더 FPS / 드롭 (녹화 ON) | — | **`27.3 fps` / `drops=0` (`b10_20=0`)** |
| USB `.mp4` 녹화 (`512x192@10fps`) | 실차 미검증 | **6/6회 저장 성공** (`52.54s / 434f / 5.43 MB`) |

---

## v0.5.9 — 어라운드뷰 화질·방향 보정

- **주행 중 `D <-> R` 변속 반대 방향 스크롤 고착 해소 (`OdometryTracker`)**:
  - 기존 `prevVKph <= 0.40 kph` 상한 조건을 제거하고, 완전 정차(`<= 0.18 kph`), 속도 저점 반등(속도 상한 없음), `0.35 kph` 이하 저속 반전 정체(`>= 220 ms`), `1,800 ms` 안전 타임아웃을 결합해 `0.5 kph` 등 높은 최저속도 변속에서도 진행 부호가 즉시 전환됩니다.
- **`1024x1024` + `GL_DEPTH_COMPONENT16` 화질 보호 FBO (`VavMesh` + `VavGlRenderer`)**:
  - 월드 FBO 해상도를 `512x512` -> `1024x1024` (`72.7 px/m`)로 4배 확대하고, 정점별 화질 깊이(`qDepth`, `dBeh=0.58 m` 부근 최적) 기반 하드웨어 깊이 테스트로 근거리 선명 픽셀이 원거리 흐린 프레임·3D 차체에 덮이지 않도록 보호합니다.
  - 퓨즈 범위(`dBeh 0.16~2.05 m`, `|y| <= 1.95 m`)와 직후방 라이브 웨지(`0.16~0.85 m`, `alpha=0.82`)를 다듬어 이중상 잔상과 외곽 3D 번짐을 줄이고, `SurfaceTexture.getTimestamp()` 기반 포즈 매칭 + `camera_latency_ms` 기본값을 `60 ms`로 조정했습니다.
- **2단계 가이드라인 마스킹**:
  - 빨강·파랑 가이드라인 및 테두리는 타이트 스텝으로 무조건 제거하고, 노랑만 넓은 스텝(`2.2x`)으로 블록 판별(`ySolid`)을 수행해 `~10 px` 노란 가이드라인은 지우되 **`~45 px` 노란 스토퍼·주황 바닥 마킹은 보존**합니다.
- **USB 녹화 KitKat 인코더 수정 (`RecordingPolicy` + `VavVideoRecorder` + `VavGlEngine`)**:
  - Android 4.4.2 KitKat `OMX.google.h264.encoder`(`SoftAVCEncoder`)의 `AVC_LEVEL2` `396` 매크로블록(`MaxFS`) 제한에 맞춰 소프트웨어 프로파일 사다리(`512x192` -> `480x192` -> `352x144` -> `320x128`)를 적용하고 `640x256` 초과 실패를 방지했습니다.
  - `prepare()` 단계의 `80 ms` 비동기 `OMX_EventError` 프로브, 첫 인코딩 프레임 수신 후 `MediaMuxer.addTrack()/start()` 지연 시작, EOS 역압 교착 해소, stage 태그 오류 기록 및 쿨다운 제한 코덱 logcat 진단, 종료된 인코더 자동 분리를 추가했습니다(`v0.5.10` 실차 `6/6`회 `.mp4` 저장 검증 완료).

---

## v0.5.7 ~ v0.5.8 — 토글형 USB 녹화 (실험적)

- `record_video` 토글(기본 `false`), `RecordingPolicy`, `VavVideoRecorder`, `sync-probe.sh` `recordings/*.mp4` USB 이동을 추가했습니다.
- **v0.5.8 상태**: `640x256` 설정에서 `OMX.google.h264.encoder` `encodeLoop()` `IllegalStateException`이 발생했으며 `v0.5.9`에서 수정되어 `v0.5.10` 실차에서 검증 완료되었습니다.

---

## v0.5.5 ~ v0.5.6 — P3 초고속 진입 & `YUY2` 포맷 확정

- `VavGlEngine`: 영속 `EGL14` 컨텍스트·셰이더·월드 FBO를 부팅 시 사전 워밍(`354 ms`)하고 매 세션 재사용(`13~14 ms`)합니다.
- `gear_r_preopen` + `ty=2045` 오버레이: `VCU1 gear=7` 감지 즉시 선행 오픈 후 순정 `RearCamera.open()` 무중단 인계로 실차 **`gearR -> firstRender = 652 ms`**를 달성했습니다(순정 `open() 1,259 ms`보다 `-607 ms` 빠름).
- `tcc_cam` WDMA 실차 검증에 따라 `YUY2` 포맷을 고정했습니다(재시도도 `YUY2` 전용; `NV21`/`YV12`는 진단 전용).

---

## v0.5.4 — P2 30fps 단일 패리티 및 미세 버벅임 제거

- `FramePacer` 30fps 단일 필드 패리티 고정 + 매 프레임 `updateTexImage()` 즉시 drain (`BufferQueue` 정체 방지)
- `SurfaceTexture` 콜백 전용 `HandlerThread("vav-st-cb")` 오프로드, `CanSignals.snapshotInto()` 핫패스 무할당, `MIN_FUSE_INTERVAL_MS=60`, `GLSurfaceView` -> `SurfaceView` + FBO `glClear` 최적화

### 실차 검증 (`v0.5.2` -> `v0.5.4`)

| 항목 | `v0.5.2` | `v0.5.4` |
|---|---|---|
| `st_ts_dt` `b20_40` (`b10_20`) | `26.0%` | `96.4%` (`b10_20 0%`) |
| `draw_nonfuse` p50 | `11.91 ms` | `3.19 ms` |
| `draw_fuse` p50 | `13.26 ms` | `3.64 ms` |
| `SurfaceFlinger queued-frames` | `3` | `0` |
| 커널 `SKIPPED FRAME` / `GC_FOR_ALLOC` | — | `0` / `0` |

---

## v0.5.2 — P1 실차 성능·지연 계측

- `PerfMetrics` (핫 패스 제로 할당): 프레임 도착/렌더/드롭 카운트, `onDrawFrame` fuse vs non-fuse 시간 및 렌더 간격 p50/p95/p99를 계측합니다.
- `SurfaceTexture.getTimestamp()` 클럭 도메인 및 프레임 간격 버킷(`10-20ms` vs `20-40ms`)을 계측합니다.
- 상시 `sharedHscan` 기반 `VCU1 gear=7` -> `RearCamera.open` -> `Camera.open` -> 첫 프레임 -> `onDrawFrame` 진입 타임라인을 계측합니다(`vav_live_gl`·`telemetry_only` 모두 지원).
- YUY2 vs NV21 포맷 시도/재시도 통계, GC/힙/`logcat` 스냅샷(`gc_logcat.txt`), `dumpsys SurfaceFlinger` 직접 + `.sf_req` 루트 폴백 수집을 추가했습니다.
- HUD 실시간 계측(`A/R/D/F/N`) 및 `probe_boot.log` 1줄 요약(`P1_SUM`)을 출력합니다.

---

## v0.5.1 — P0 안정화·안전성·USB I/O 경량화

- `VavLiveGlBridge.stop()` 종료 순서를 재정렬(즉시 `View.INVISIBLE` -> `Camera.stopPreview()/release()` 선행 -> `onPause()`/`SurfaceTexture.release()`/`removeViewImmediate()`)하고 `awaitCameraClosed(1500)` 동기화 + 1회 재시도로 `cam.release()` 행 및 순정 복귀 레이스를 차단했습니다.
- `RearCamera.Parameters` 캐시(`cachedStockParams`)로 폴백 시 `getParameters()` 실패를 방지하고, 기본 `capture_mode`를 `vav_live_gl`로 통일했습니다.
- `BootLogger` 비동기 큐(용량 512, `UncaughtExceptionHandler` 크래시 flush)와 밀리초·시퀀스 세션 디렉터리명(`-SSS-NNN`)을 적용했습니다.
- `debug_logging`(기본 `false`, 세션 CSV/리포트/USB 동기화 토글) 및 `force_fallback_test`(기본 `false`, 1.0초 후 순정 폴백 강제 검증) 설정을 추가했습니다.
- `sync-probe.sh`: `renice 19` + `ionice idle`, `.camera_active` PID 감시 중 USB 복사 유예, `hmgapid usb` `/VAV_PROBE` 경로 정규화, 변경 감지 복사 적용 및 5초 heartbeat 복사를 제거했습니다.

---

## v0.5.0 — 초기 릴리즈 주요 특징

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
