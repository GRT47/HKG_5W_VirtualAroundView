# HKG Virtual Around View (`vav-probe` v0.5.11)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 궤적을 합성합니다.

---

## 문서 목차 (페이지별 안내)

| 페이지 | 내용 |
|---|---|
| [설치 · 빌드 · PC 도구](docs/install.md) | HMG-API / NEMESIS USB 설치, PowerShell 빌드, 오프라인 분석 도구 |
| [모듈 설정 가이드](docs/settings.md) | `vav-probe/settings.json` 전체 22개 옵션 및 권장값 |
| [시뮬레이션 및 실차 검증](docs/simulation.md) | `v0.5.9` vs `v0.5.10` 실차 비교, `v0.5.8 -> v0.5.9` 시뮬레이션, BEV 모자이크·캘리브레이션 결과 |
| [버전별 변경 이력](docs/changelog.md) | `v0.5.0` ~ `v0.5.11` 상세 변경사항 및 실차 성능 지표 |

---

## 미리보기

![v0.5.9 실차 vs v0.5.10 실차 비교](docs/images/07_v059_vs_v0510_realcar_comparison.jpg)

기아 니로 EV 실차 **동일 주차 구역**에서 촬영한 `v0.5.9` 화면(좌)과 `v0.5.10` 내장 USB `.mp4` 녹화(우) 비교 결과입니다. — [전체 실차 검증 및 시뮬레이션 결과 보기 ->](docs/simulation.md)

---

## 최신 버전 하이라이트 (`v0.5.11`)

- **콜드부팅 직후 첫 후진 진입 가속 (`cold_boot_prewarm`)**: 부팅 완료 1.2초 후 카메라 HAL·`RearCamera` 파라미터 캐시를 백그라운드로 1회 사전 워밍하고 리플렉션 껍데기 폴백 및 부팅 직후 `R`단(`prevGear < 0`) `gear_r_preopen`까지 연동해, 첫 후진 세션의 `3.1초` 지연을 후속 세션(`~0.4초`) 수준으로 단축하도록 개선했습니다(실차 콜드부팅 검증 예정).
- **4륜 Ackermann 자동 조향비 학습 보정 · 중복 저장 제거 (`OnlineSteerCalibrator`)**: 전륜·후륜 속도비(`cos(delta) = v_rear / v_front`) 융합과 저속 풀락 게이트(`>= 1.05 kph`), 급조타 필터(`sasSpd <= 25`)를 추가해 조향비 자동 학습의 상향 편향을 교정하고 `auto_cal.txt` 중복 저장을 제거했습니다.
- **정차 초기 라이브 웨지 PGS 보간 (`FS_WEDGE` `uInpaint`)**: 출발 직전(`cumDist < 0.30 m`) FBO가 비어 있을 때 라이브 웨지의 순정 가이드라인 자리에 주변 픽셀을 보간해 초기 검은 사선 공백을 없앱니다.
- **`v0.5.10` 동일 주차면 실차 검증 기반 (`2026-12-01` + USB `.mp4` 녹화)**:
  - **회전각 정합**: 총 회전각 **`-80.15°` -> `-88.79°`** (`SR=13.35 auto`, 측면 `~16 cm` 단차 · PGS 그림자 흉터 제거)
  - **내장 USB 녹화 (`record_video`)**: KitKat SW H.264 `512x192@10fps` **6/6회 전량 저장 성공** (`52.54초 / 434프레임 / 5.43 MB`, 폐기 `0`)
  - **진입·렌더 성능 (녹화 ON 상태)**: 기어 R -> 첫 화면 **`386 ms`**, **`27.3 fps`**, **`drops 0`**

[전체 변경 이력 보기](docs/changelog.md) · [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)

---

## 빠른 시작 (HMG-API USB 설치)

1. [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.11-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다 (`USB:\HMGAPI\updates\vav-probe-0.5.11.zip`, `USB:\VAV_PROBE\.keep`).
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. NEMESIS 설치 및 소스 빌드 방법은 [상세 설치·빌드 가이드](docs/install.md)를 참고하세요.

> **참고**: `record_video` USB 녹화 기능은 `v0.5.10` 실차에서 `512x192@10fps` H.264 `.mp4` 6/6회 저장 검증이 완료되었습니다 (기본값 `false`, 녹화 ON 기준 `rToRend 386 ms`, `27.3 fps`, `drops 0`). 자세한 내용은 [설정 가이드](docs/settings.md)와 [변경 이력](docs/changelog.md)을 참고하세요.
