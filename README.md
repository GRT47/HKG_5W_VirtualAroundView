# HKG Virtual Around View (`vav-probe` v0.5.10)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 궤적을 합성합니다.

---

## 문서 목차 (페이지별 안내)

| 페이지 | 내용 |
|---|---|
| [설치 · 빌드 · PC 도구](docs/install.md) | HMG-API / NEMESIS USB 설치, PowerShell 빌드, 오프라인 분석 도구 |
| [모듈 설정 가이드](docs/settings.md) | `vav-probe/settings.json` 전체 21개 옵션 및 권장값 |
| [시뮬레이션 및 실차 검증](docs/simulation.md) | `v0.5.9` vs `v0.5.10` 실차 비교, `v0.5.8 -> v0.5.9` 시뮬레이션, BEV 모자이크·캘리브레이션 결과 |
| [버전별 변경 이력](docs/changelog.md) | `v0.5.0` ~ `v0.5.10` 상세 변경사항 및 실차 성능 지표 |

---

## 미리보기

![v0.5.9 실차 vs v0.5.10 실차 비교](docs/images/07_v059_vs_v0510_realcar_comparison.jpg)

기아 니로 EV 실차 **동일 주차 구역**에서 촬영한 `v0.5.9` 화면(좌)과 `v0.5.10` 내장 USB `.mp4` 녹화(우) 비교 결과입니다. — [전체 실차 검증 및 시뮬레이션 결과 보기 ->](docs/simulation.md)

---

## 최신 버전 하이라이트 (`v0.5.10`)

- **선회 정합 · 계단 단차 · 가이드라인 이음새 보정**: 조향비를 니로 EV(DE) 제원 **`13.3:1`**로 교정하고 후륜 좌/우 휠속도 차 상보 융합(게이트 적용)을 추가했으며, `uDepthBias` 최신성 깊이 모듈레이션 + 넓은 가이드라인 그림자 억제(`uSteps`) + 라이브 웨지 페더링(`alpha=0.68`)을 적용했습니다.
- **상시 백그라운드 자동 조향비 · 영점 학습 (`OnlineSteerCalibrator`)**: 직진 주행(`D` 6~90 km/h) 중 `SAS11` 영점 오프셋을, 저속 주차 선회(`1.8~14 km/h`, `|SAS| >= 90°`) 중 실효 조향비를 자동 학습해 `auto_cal.txt`에 영구 저장·복원합니다.
- **차량 내 즉시 조절 가능한 튜닝 노브 4종 (`settings.json`)**: `steer_ratio`(`auto` 또는 수동 `12.5~14.5`), `sas_zero_cal`, `wheel_diff_weight`(`0~70%`), `yaw_offset_deg`(`-3.0°~+3.0°`)를 추가하고 HUD 배지에 `SR:` 상태를 표시합니다.
- **실차 검증 완료 (`2026-12-01` 동일 90° 주차면 + USB `.mp4` 녹화)**:
  - **회전각 정합**: 총 회전각 **`-80.15°` -> `-88.79°`** (`SR=13.35 auto`, 측면 `~16 cm` 단차 · PGS 그림자 흉터 제거)
  - **내장 USB 녹화 (`record_video`)**: KitKat SW H.264 `512x192@10fps` **6/6회 전량 저장 성공** (`52.54초 / 434프레임 / 5.43 MB`, 폐기 `0`)
  - **진입·렌더 성능 (녹화 ON 상태)**: 기어 R -> 첫 화면 **`386 ms`**, **`27.3 fps`**, **`drops 0`**

[전체 변경 이력 보기](docs/changelog.md) · [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)

---

## 빠른 시작 (HMG-API USB 설치)

1. [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.10-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다 (`USB:\HMGAPI\updates\vav-probe-0.5.10.zip`, `USB:\VAV_PROBE\.keep`).
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. NEMESIS 설치 및 소스 빌드 방법은 [상세 설치·빌드 가이드](docs/install.md)를 참고하세요.

> **참고**: `record_video` USB 녹화 기능은 `v0.5.10` 실차에서 `512x192@10fps` H.264 `.mp4` 6/6회 저장 검증이 완료되었습니다 (기본값 `false`, 녹화 ON 기준 `rToRend 386 ms`, `27.3 fps`, `drops 0`). 자세한 내용은 [설정 가이드](docs/settings.md)와 [변경 이력](docs/changelog.md)을 참고하세요.
