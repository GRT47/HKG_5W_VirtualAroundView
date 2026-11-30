# HKG Virtual Around View (`vav-probe` v0.5.9)

기아 니로 EV(`DE22EV.KOR.S5W_M`, Gen5W Android 4.4.2 API 19, `1920x720@60fps`, Mali-400 MP2 OpenGL ES 2.0) 순정 헤드유닛에서 **후방카메라 1개 기반 실시간 가상 어라운드뷰(VisioPark 1 스타일 시간차 BEV 모자이킹)**를 구현한 **HMG-API / NEMESIS 패키지**입니다.

순정 `RearCamera(0)` Direct Display 대신 `Camera(0) -> SurfaceTexture` 제로 카피 GPU 경로(`vav_live_gl`, 기본)로 좌측 라이브 후방 영상(`1140x720` 또는 `1280x720`)과 우측 자차 중심 탑뷰 BEV(`640x720`)를 분할 렌더링하며, `hscan_mux` 실시간 오도메트리(`WHL_SPD11`, `SAS11`, `VCU1`)로 누적한 바닥 모자이크 위에 순정 `cam_pdw_car` 탑다운 차량 스프라이트와 동적 Ackermann 조향 궤적을 합성합니다.

---

## 문서 목차 (페이지별 안내)

| 페이지 | 내용 |
|---|---|
| [설치 · 빌드 · PC 도구](docs/install.md) | HMG-API / NEMESIS USB 설치, PowerShell 빌드, 오프라인 분석 도구 |
| [모듈 설정 가이드](docs/settings.md) | `vav-probe/settings.json` 전체 17개 옵션 및 권장값 |
| [시뮬레이션 및 실차 검증](docs/simulation.md) | `v0.5.8` vs `v0.5.9` 비교, BEV 모자이크, 블렌딩·캘리브레이션 결과 |
| [버전별 변경 이력](docs/changelog.md) | `v0.5.0` ~ `v0.5.9` 상세 변경사항 및 실차 성능 지표 |

---

## 미리보기

![v0.5.8 실차 vs v0.5.9 시뮬레이션 비교](docs/images/05_v058_vs_v059_comparison.jpg)

`36.6초` 실차 주차 영상 리플레이 기준 `v0.5.8` 실차 화면과 `v0.5.9` 보정 파이프라인 비교 결과입니다. — [전체 시뮬레이션 및 캘리브레이션 결과 보기 ->](docs/simulation.md)

---

## 최신 버전 하이라이트 (`v0.5.9`)

- **주행 중 `D <-> R` 변속 반대 방향 스크롤 고착 해소 (`OdometryTracker`)**: 완전 정차, 속도 상한 없는 저점 반등, 저속 반전 정체(`>= 220 ms`), `1,800 ms` 타임아웃을 결합해 `0.5 kph` 등 구름 변속에서도 진행 부호를 즉시 전환합니다.
- **`1024x1024` + `GL_DEPTH_COMPONENT16` 화질 보호 FBO (`VavMesh` + `VavGlRenderer`)**: `qDepth` 하드웨어 깊이 테스트로 근거리 선명 픽셀을 보호하고 `SurfaceTexture.getTimestamp()` 포즈 매칭(`camera_latency_ms` 기본 `60 ms`)으로 이중상 잔상을 줄였습니다.
- **2단계 가이드라인 마스킹**: 빨강·파랑 가이드라인 및 `~10 px` 노란 가이드라인은 제거하고 **`~45 px` 노란 스토퍼·주황 바닥 마킹은 보존**합니다.
- **USB 녹화 KitKat 인코더 수정 (`VavVideoRecorder`)**: `OMX.google.h264.encoder` (`AVC_LEVEL2` `396` 매크로블록 한도)에 맞춘 소프트웨어 프로파일 사다리(`512x192` -> `480x192` -> `352x144` -> `320x128`), `prepare()` 비동기 오류 프로브 및 지연 `MediaMuxer` 시작을 반영했습니다.

[전체 변경 이력 보기](docs/changelog.md) · [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)

---

## 빠른 시작 (HMG-API USB 설치)

1. [GitHub Releases](https://github.com/GRT47/HKG_5W_VirtualAroundView/releases)에서 `vav-probe-0.5.9-hmgapi-usb.zip`을 받아 FAT32/exFAT USB 루트에 압축 해제합니다 (`USB:\HMGAPI\updates\vav-probe-0.5.9.zip`, `USB:\VAV_PROBE\.keep`).
2. 차량 USB 포트에 연결하고 **HMG-API** 앱에서 **Check USB updates** -> **Apply changes**를 실행합니다.
3. NEMESIS 설치 및 소스 빌드 방법은 [상세 설치·빌드 가이드](docs/install.md)를 참고하세요.

> **참고**: `record_video` USB 녹화 기능은 `v0.5.9`에 KitKat `OMX.google.h264.encoder` (`AVC_LEVEL2` `396` MB) 수정이 반영되었으며(기본값 `false`), 실차 `.mp4` 저장 검증 대기 중입니다. 자세한 내용은 [설정 가이드](docs/settings.md)와 [변경 이력](docs/changelog.md)을 참고하세요.
