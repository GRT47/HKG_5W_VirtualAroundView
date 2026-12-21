[홈 (README)](../README.md) · [설치 · 빌드](install.md) · **설정 가이드** · [시뮬레이션](simulation.md) · [변경 이력](changelog.md)

---

# 모듈 설정 가이드 (`vav-probe/settings.json` · 차량 대시보드)

> **차량 내 바로 제어 (`v0.5.13+`)**: 헤드유닛 전체 앱 메뉴 또는 핸들 **★ 사용자 버튼**의 **`어라운드뷰 설정`** 앱에서 아래 27개 전체 옵션을 원터치 토글 · `[-]`/`[+]` 스텝퍼로 조절할 수 있으며, 변경 즉시 `HmgApi.saveSettings()`로 저장되어 재부팅 없이 다음 후진부터 반영됩니다.

## 1. 기본 동작 및 화면 구성

**아반떼 CN7 (2020)**에서는 차량 CAN 프로파일을 **자동**으로 두세요. 제품명이 `CN7` 또는 `CN7.`로 시작하는 해당 모델에서 `cn7` 프로파일을 선택합니다. 수동 `ikpe2`는 G70 보정값을 사용합니다. CN7 전용 캘리브레이션은 [Cal Studio 안내](install.md#cn7-cal-studio)를 참고하세요.

`vav_live_gl`에서 CN7은 순정 UI 보존을 위해 1140+640 분할과 순정 창 내부 표시를 사용합니다. 전체 화면, 최상단 레이어, 카메라 사전 열기 설정은 적용하지 않으며 순정 복구를 켭니다. 호환되는 창을 찾지 못하면 순정 화면을 유지합니다. 경고 UI와 자동 종료가 실차에서 확인되기 전까지 **순정+CAN**을 권장합니다.

| 키 | 기본값 | 선택지 / 설명 |
|---|---|---|
| `capture_mode` | `vav_live_gl` | 동작 모드 (`vav_live_gl` 권장, `camera_api_replace`, `rearcam_id1_gl`, `telemetry_only`) |
| `layout_mode` | `split_1140_640` | 분할화면 레이아웃 (`split_1140_640`: `1140x720 + 640x720` 좌측 순정 버튼 유지 / `fullscreen_split`: `1280x720 + 640x720` 전체화면) |
| `overlay_layer` | `rear_camera` | 윈도우 레이어 (`rear_camera` + `SplitScreenGuard` 권장 / `above_split`: `2045`/`2046` 시도 후 `2035` 폴백) |
| `preview_size` | `default` | 카메라 해상도 (`default`: `tcc897x`는 `720x480`, `tcc803x`는 `1280x720` 자동 / 수동 `720x480`, `640x480`, `1280x720`) |
| `preview_format` | `default` | 카메라 픽셀 포맷 (`default`/`yuy2`: YUY2 권장 / `nv21`, `yv12`: Gen5W 화면 깨짐 진단 전용) |
| `show_hud_badge` | `true` | 라이브 FPS / 기어 / 속도 / 조향각 및 P1 계측(`A/R/D/F/N`) GL HUD 배지 표시 |

---

## 2. 어라운드뷰 보정 및 안전

| 키 | 기본값 | 선택지 / 설명 |
|---|---|---|
| `camera_latency_ms` | `60` | 카메라-CAN 지연 보정 (`0`, `30`, `60`, `120`, `200`, `350` ms) |
| `can_profile_mode` | `auto` | 차량 CAN 프로파일 감지 (`auto`: 자동 감지 권장 — `DE22EV`/`IKPE2`/`CN7`/학습값, `de22ev`, `ikpe2`, `learned`) |
| `can_learn_mode` | `false` | 신규 차종용 10단계 가이드 CAN 학습 모드 (시작 전 전·후진 2~3m 안전 평지 주의 팝업 표시, 완료 시 `auto_can_profile.json` 저장 후 자동 `OFF`) |
| `can_profile_reset` | `false` | 저장된 CAN 학습/감지 파일(`auto_can_profile.json`)을 삭제하고 자동 감지를 처음부터 재시작 (`기본값 복원` 시에도 함께 실행) |
| `steer_ratio` | `auto` | 조향비 보정 (`auto`: 저속 주차 자동 학습 / `12.5`, `13.0`, `13.3`, `13.8`, `14.5` 수동 지정) |
| `sas_zero_cal` | `true` | 직진 주행(`D` 6~90 km/h) 중 조향각(`SAS11`) 영점 오프셋 자동 학습·보정 |
| `wheel_diff_weight` | `45` | 선회 시 후륜 좌/우 휠속도 차 상보 융합 비중 (`0`, `25`, `45`, `70`%) |
| `yaw_offset_deg` | `-2.0` | 후방카메라 장착 요(Yaw) 미세 트림 (`-3.0`, `-2.5`, `-2.0`, `-1.5`, `-1.0`, `-0.5`, `0.0` ~ `+3.0` deg) |
| `pitch_offset_deg` | `+2.0` | 후방카메라 피치(Pitch) 미세 트림 (`-2.0` ~ `+3.0` deg, `0.5°` 간격; 사다리꼴 왜곡 보정) |
| `live_rear_wedge` | `true` | 후방 범퍼 직후 라이브 바닥 스트립 합성 |
| `enable_hscan` | `true` | `hscan_mux` 실시간 차속·조향각·기어 오도메트리 수신 |
| `auto_fallback` | `true` | 3.0초 내 프레임 미수신 시 순정 Direct Display 자동 복귀 |
| `cold_boot_prewarm` | `true` | `sys.boot_completed=1` 직후 `CameraService` 조기 기동 + `IPgsService` 핸드오버(`disableCMControl()`) 확인 후 `Camera(0)` + `RearCamera` 1회 HAL 예열 수행 (콜드부팅 중 순정 `earlycamera` 보호) |
| `show_ready_notice` | `true` | 부팅 후 핸드오버·HAL 예열 완료 시 화면 상단에 `어라운드뷰 준비 완료` 배너를 `3.0초`간 표시 후 자동 닫힘 (후진 시 즉시 숨김) |

---

## 3. 실험적 기능 및 진단 · 테스트

| 키 | 기본값 | 설명 |
|---|---|---|
| `record_video` | `false` | 후진 시 좌측 카메라 + 우측 어라운드뷰 합성 `.mp4` USB 녹화 (기본 off, `v0.5.10` 실차 검증 완료) |
| `debug_logging` | `false` | 세션 디렉터리/CSV/리포트/`.done` 기록 및 USB 동기화 활성화 (P1 계측 수집 시 `true`) |
| `force_fallback_test` | `false` | 1.0초 스트리밍 후 강제 순정 Direct Display 폴백 전환 검증용 테스트 토글 |

> **참고 (`record_video`)**: `v0.5.9`에 반영된 KitKat `OMX.google.h264.encoder` (`AVC_LEVEL2` `396` MB) 수정(`512x192` 이하 프로파일 사다리·비동기 오류 프로브·지연 `MediaMuxer` 시작)이 `v0.5.10` 실차에서 **6/6회 `.mp4` 저장 성공**(`512x192@10fps`, 녹화 ON 기준 `27.3 fps`, `drops 0`)으로 검증되었습니다. 기본값은 `false`입니다.

---

## 4. 진단 녹화기 전용 옵션 (`camera_api_replace` / `rearcam_id1_gl` 모드 전용)

| 키 | 기본값 | 선택지 / 설명 |
|---|---|---|
| `target_fps` | `10` | 프레임 덤프 FPS (`5`, `10`, `15`) |
| `max_duration_sec` | `90` | 최대 녹화 시간 (`30`, `60`, `90`, `120` sec) |
| `max_session_mb` | `40` | 세션 최대 용량 (`20`, `40`, `80` MB) |
| `dump_raw_frames` | `true` | 초기 무손실 RAW 프레임 3장 저장 |
