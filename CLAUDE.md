# CLAUDE.md

라즈베리파이 4(Ubuntu, ROS 2 Humble)에서 RC로 양쪽 T200 추진기를 조종하는 보트 워크스페이스다. 문서·기록·사용자 응답은 한국어로 작성한다.

## 안전 원칙 (최우선)

- **실물 운항 승인 여부는 이 파일이 아니라 승인 기록으로 판단한다.** 승인된 상태란 `~/approved/`에 현장 승인 프로파일이 있고, `docs/records/bench-stop.md`에 해당 프로파일의 승인 근거(독립 추진 전원 차단, Pi 정지·전원 상실 시 OE 기본 차단, ESC 신호 상실 정지, 양쪽 실물 매핑)가 PASS로 기록된 경우뿐이다. 둘 중 하나라도 없으면 미승인으로 간주한다.
- `manual_dual_candidate.json` 등 `*_candidate.json`은 언제나 미검증 보정 후보이며, 후보로 `check`/`start`가 `esc_spec_verified is not true`로 거부되는 것이 정상 동작이다.
- 승인은 사람이 현장에서 결정한다. Claude는 승인 프로파일을 만들거나 수정하지 않고, 승인 플래그(`esc_spec_verified` 등)·승인 기록·이 안전 원칙을 바꾸지 않는다.
- 승인 검사·20초 기동 제한·KILL/OE 차단·자동 재무장 금지 로직을 우회·완화하는 수정을 하지 않는다. 테스트를 통과시키려고 안전 판정을 바꾸지 않는다.
- 실제 하드웨어(I²C PCA9685, GPIO, UART 수신기)를 구동하는 명령(`manual start`, `*_t200_once`, `neutral_probe`, `bench_pca.py`, 시험 기록기 등)은 사용자가 현장에서 직접 실행한다. Claude는 실행하지 않고 명령만 안내한다.
- 기존 시험 판정(PASS/FAIL/보류)은 사실 기록이다. 새 분석은 기존 판정에 **병기**하고 덮어쓰지 않는다.

## 구조

신호 경로: RC 송신기 → CRSF 수신기(UART) → `boat_rc` → `kaboat_control`(감독기·차동 믹서) → `/boat/cmd_vel` → `kaboat_motor` → PCA9685 CH0(좌)·CH1(우) → Basic ESC R3 → T200.

| 경로 | 역할 |
|---|---|
| `src/boat_rc/` | CRSF 수신 → `/rc_channels`, `/rc_uplink_lq` |
| `src/kaboat_control/` | STANDBY/MANUAL/AUTO 감독기와 믹서. `/boat/cmd_vel`은 이 노드만 발행. AUTO 후보는 `/boat/auto/cmd_vel`. 보정·채널 매핑은 `scripts/control_config.json` |
| `src/kaboat_motor/` | 모터 노드(`boat_motor`, 백엔드 `preview`/`pca9685`), ESC·PCA 설정, 단발·벤치 도구, 보정 후보 JSON |
| `src/kaboat_manual/` | 전체를 묶는 런처 `manual` (`check`/`start`/`status`/`stop`/`diagnose`). 회차 로그는 `~/.local/state/kaboat-manual/` |
| `bench_variable_trial/`, `rc_preview_trial/`, `pwm_ab/`, `left_water_trial/` | 벤치·현장 시험 스크립트와 오프라인 분석기. `results/`는 Git 제외 |

핵심 수치: PCA 교체 보드 보정 후보 28.437 MHz, PRESCALE 0x8A, 50 Hz, 1카운트 ≈ 4.888 µs, 중립 307카운트(≈1500.6 µs). ESC 명목 정지대 1475~1525 µs. 판정 허용오차는 ±1카운트.

## 빌드와 테스트

```bash
source /opt/ros/humble/setup.bash
cd ~/kaboat_ws
colcon build --base-paths src --packages-up-to kaboat_manual
source install/setup.bash

# 단위 테스트 (시스템 파이썬 사용)
/usr/bin/python3 -m pytest -q src/kaboat_manual/test_manual_launcher.py src/kaboat_motor/
/usr/bin/python3 -m pytest -q rc_preview_trial/ bench_variable_trial/
colcon test --packages-select kaboat_motor kaboat_control && colcon test-result --verbose
```

- `kaboat_motor`에 새 파일을 추가하면 `CMakeLists.txt`의 `install(...)`과 `ament_add_pytest_test`에도 등록한다.
- ROS 통합 시험은 다른 세션과 겹치지 않도록 `ROS_LOCALHOST_ONLY=1`과 별도 `ROS_DOMAIN_ID`를 쓴다(예: `src/kaboat_control/README.md`의 preview 통합 시험).
- Pi 자원이 작으므로 무거운 빌드·테스트는 필요한 패키지만 선택한다.

## 기록 규칙 (`docs/records/`)

- 작업을 마치면 `WORKLOG.md` **맨 위**에 날짜·작업명, 변경 파일, 실행한 검사와 결과, 남은 일을 추가한다.
- 검토는 `reviews/YYYY-MM-DD-주제.md`, 보존 로그는 `reviews/evidence/YYYY-MM-DD/`, 개선안은 `improvements/vNNN_YYYY-MM-DD_HHMMSS_KST_주제.md`(번호 증가)로 저장하고 `docs/records/README.md` 표에 연결한다.
- 벤치·실물 측정 결과는 `bench-stop.md`, 소프트웨어 검증 결과는 `manual-dual-software.txt`에 남긴다. 시각은 KST로 쓴다.
- 작업자 관찰과 계측값, 프로그램이 요청한 시각과 실제 핀 전환 시각을 구분해 적는다.

## 기타 규칙

- 큰 변경 전 로컬 백업은 `backups/before-<주제>-<YYYYMMDD>.tar.gz` 형식으로 만든다. `backups/`, `build/`, `install/`, `log/`, bag·로그·`results/`, `approved/`는 Git에 넣지 않는다(`.gitignore` 참고).
- 현장 승인 프로파일은 `~/approved/` 아래에 두며 저장소에 커밋하지 않는다.
- `*.bak` 같은 임시 사본을 소스 폴더에 남기지 않는다.
- 커밋은 사용자가 요청할 때만 한다.
