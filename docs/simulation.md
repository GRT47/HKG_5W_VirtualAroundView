[홈 (README)](../README.md) · [설치 · 빌드](install.md) · [설정 가이드](settings.md) · **시뮬레이션** · [변경 이력](changelog.md)

---

# 시뮬레이션 및 실차 검증 결과

## 1. `v0.5.8` 실차 화면 vs `v0.5.9` 보정 시뮬레이션 비교 (36.6초 실차 주차 영상 리플레이)

실차 `v0.5.8` 주행 촬영 영상(`1140x720` 좌측 라이브 + `640x720` 우측 어라운드뷰)을 화면 투시 정류한 뒤 `v0.5.9` GPU 보정 파이프라인을 적용해 비교한 결과입니다. (해당 주행은 `debug_logging=off` 상태였으므로 궤적은 정류 영상의 2-DOF BEV 비주얼 오도메트리로 복원했습니다.)

- `t=13~18.5s` `D -> R` 변속 반대 스크롤 고착 해소
- 흰색 주차선·주황 바닥 화살표·노란 스토퍼 선명도 개선 확인

![v0.5.8 실차 vs v0.5.9 시뮬레이션 비교](images/05_v058_vs_v059_comparison.jpg)

![v0.5.9 전체 월드 BEV 모자이크 및 복원 궤적](images/06_v059_world_mosaic.jpg)

---

## 2. 54.4초 실차 주차 오프라인 BEV 스티칭 및 캘리브레이션 검증 (`1280x720` 101프레임 + `hscan_mux`)

기아 니로 EV 실차에서 54.4초간 수집한 주차 세션(`1280x720` 후방 영상 101프레임 + `hscan_mux` 오도메트리)으로 오프라인 BEV 스티칭과 카메라 파라미터 캘리브레이션을 검증한 결과입니다.

### 2.1 분할화면 가상 어라운드뷰 (`Smooth Sigmoid`, 54.4초 실차 주차)

![실차 분할화면 가상 어라운드뷰 시뮬레이션](images/03_vav_split_keyframes.jpg)

### 2.2 전체 월드 BEV 모자이크 및 HSCAN 폐루프 궤적

- 누적 주행 거리 `16.19 m`, 종점 위치 오차 `0.28 m`, 헤딩 오차 `0.03°`

![전체 월드 BEV 모자이크](images/02_world_mosaic_smooth.jpg)

### 2.3 블렌딩 방식 3종 선명도 비교 (`EMA` vs `Hard Sharp` vs `Smooth Sigmoid`)

![블렌딩 3종 비교](images/04_blending_3way_comparison.jpg)

### 2.4 카메라 캘리브레이션, PGS 가이드라인/범퍼 마스크 및 단일 프레임 역투영

![캘리브레이션 및 마스크 검증](images/01_calibration_check.jpg)
