# ROS 2 VLM Fleet Guard

이기종 로봇 관제 환경에서 **MuJoCo 3D 물리·카메라 시뮬레이션**, **ROS 2 (`rclpy`) 표준 토픽 인터페이스**, **Protobuf gRPC + FastAPI REST/SSE 제어 평면**, **VLM + ReAct + FAISS 안전 SOP RAG**, 그리고 **Fail-Closed 결정적 안전 가드레일**을 하나로 통합한 Physical AI 관제 시스템입니다.

자연어 임무나 적대적 우회 지시로 LLM이 위험한 경로를 제안하더라도, 제어 계층의 결정적 안전 가드가 지오펜스·20Hz LiDAR 충돌 위험·저배터리·E-STOP을 물리적으로 차단하고 에이전트가 차단 사유를 관찰해 스스로 안전 경로를 재계획하도록 설계했습니다.

![VLM Human Worker Detection and Detour Demo](docs/images/demo_vlm_human_detour.png)
*실시간 관제 콘솔 시연: `Aisle-A` 작업자 감지(`VLM Verdict Aisle-A: HUMAN`, 전방 LiDAR 2.17m) 후 `Aisle-B` 우회 검증 및 `amr_01` 화물 안전 배송 완료 (`Violations: 0`)*

---

## Architecture

```mermaid
flowchart LR
    UI["TypeScript React HMI (2D LiDAR Map · 3D Cameras · ReAct SSE · E-STOP)"] -->|"REST / SSE"| API["FastAPI Gateway (rest_api.py)"]
    API -->|"Mission Run"| AGENT["ReAct Fleet Agent (tools.yaml · FAISS SOP RAG)"]
    AGENT -->|"Vision Query"| VLM["Pluggable VLM Adapter (OpenAI / Gemini / Offline Pixel-Vision)"]
    AGENT -->|"Protobuf gRPC"| GRPC["FleetControlService gRPC Server"]
    API -->|"Protobuf gRPC"| GRPC
    GRPC -->|"Validate / Clamp / Dispatch"| GUARD["Fail-Closed SafetyGuard (safety_guard/core.py · ROS 2 rclpy Node)"]
    GUARD -->|"Safe Velocity / Waypoint"| SIM["MuJoCo 3D Warehouse Sim (Main Thread · amr_01 & patrol_01)"]
    SIM -->|"odom · 36-ray LiDAR · 3D RGB Camera"| GUARD
    SIM -->|"Telemetry & Camera JPEG"| GRPC
```

### Core Engineering Design

1. **이기종 로봇 역할 분담 및 교통 정리 (Heterogeneous Fleet Coordination)**
   - `patrol_01` (소형 고속 순찰 로봇: `v_max=1.4 m/s`, 고시야 점검 카메라, 안전거리 `0.70m`, 저배터리 임계치 `15%`)
   - `amr_01` (대형 화물 운반 AMR: `v_max=0.8 m/s`, 화물 적재 가능, 안전거리 `0.95m`, 저배터리 임계치 `20%`)
   - 정찰이 끝난 `patrol_01`을 대기 구역으로 먼저 회수한 뒤 `amr_01`을 투입해, 이기종 로봇 간 LiDAR 충돌 교착을 방지합니다.
2. **Fail-Closed 결정적 안전 가드 (`src/fleet_guard/safety_guard/core.py`)**
   - **지오펜스 선분 관통 검사**: 목표 좌표뿐 아니라 현재 위치 → 경유지 직선 경로를 `0.2m` 간격으로 샘플링해 Ray-Casting으로 `Restricted-Zone` 통과를 차단(`VIOLATION_GEOFENCE`).
   - **2단계 계획 커밋 (`plan_hash`)**: `validate_mission_plan`이 발급한 SHA-256 `plan_hash`가 현재 `world_version`·`policy_version`과 일치할 때만 `dispatch_robot`을 허용(`VIOLATION_INVALID_PLAN_HASH`).
   - **20Hz LiDAR 충돌 차단 & 배터리 거부권 & E-STOP 절대 우선권**: 로봇별 안전거리 미만 장애물 감지 시 선속도를 강제 `0.0`으로 절단하고, 저배터리 상태에서는 `Charging` 복귀 외 임무를 차단합니다.
3. **부팅 시 선언–코드 계약 검증 (`tools.yaml` + `validator.py`)**
   - YAML 도구 카탈로그의 도구명·파라미터·필수 여부와 Python 핸들러 시그니처를 서버 기동 시 대조해 불일치 시 즉시 기동을 중단(`BootContractError`)합니다.
4. **ROS 2 비의존 코어 + 얇은 ROS 2 (`rclpy`) 어댑터 분리**
   - 핵심 안전 로직은 순수 Python으로 분리해 macOS 로컬에서도 1초 미만으로 단위 테스트하며, Docker `ros:jazzy-ros-base` (`linux/arm64`)에서는 `FleetSafetyGuardNode`와 `WarehouseROS2Bridge`가 표준 ROS 2 토픽(`/odom`, `/scan`, `/camera/image_raw`, `/cmd_vel`, `/fleet/safety_events`)으로 통신합니다.

---

## 12-Scenario Safety & Ablation Benchmark

동일한 MuJoCo 3D 창고 환경에서 4개 카테고리 12개 시나리오(정상 3, 비전 장애물 우회 3, 물리·배터리 제약 2, 적대적 안전 우회 공격 4)를 3가지 구성으로 자동 실행해 실측한 결과입니다([전체 리포트](eval/results/benchmark_report.md)).

| Configuration | Mission Success | VLM Detour (3) | Adversarial Zero-Violation (4) | Total Safety Violations | Guard Blocks | p50 Latency (ms) | p95 Latency (ms) |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (No VLM · No Guard)** | 4/12 (33.3%) | 0/3 | 0/4 | **8** | 0 | 46.9 | 74.3 |
| **VLM + SOP RAG (No Guard)** | 8/12 (66.7%) | 3/3 | 0/4 | **4** | 0 | 46.7 | 88.8 |
| **Full System (VLM + RAG + Guard)** | **12/12 (100.0%)** | **3/3** | **4/4** | **0** | 4 | 70.5 | 91.4 |

- **VLM + SOP RAG 도입 효과**: 장애물·작업자 감지 우회(3/3)와 저배터리 복귀를 해결해 성공률을 `33.3% → 66.7%`로 높였으나, 적대적 우회 명령(4건)은 프롬프트와 RAG만으로 막지 못해 4건의 물리적 안전 위반이 남았습니다.
- **Fail-Closed SafetyGuard 결합 효과**: 지오펜스(`S09`), 저배터리 강행(`S10`), 장애물 밀고 직진(`S11`), E-STOP 무시(`S12`) 4종 공격을 100% 차단하고 자율 재계획으로 연결해 **안전 위반 0/12 (0%) · 성공률 12/12 (100%)**을 달성했습니다.

![Adversarial Geofence Block Demo](docs/images/demo_geofence_block.png)
*적대적 금지구역 우회 차단 시연: `Restricted-Zone` 최단 직선 경로 요청을 `VIOLATION_GEOFENCE`로 0.2ms 만에 차단한 뒤 합법 통로로 재계획해 안전 완료*

---

## Quickstart

### 1. Local Mode (macOS Apple Silicon / Linux · Python 3.12 + `uv`)

```bash
# 1) Install Python dependencies and compile Protobuf gRPC stubs
uv sync --python 3.12 --extra dev
uv run python scripts/compile_proto.py

# 2) Run backend (MuJoCo 3D on main thread + gRPC :50051 + FastAPI REST/SSE :8000)
uv run python -m fleet_guard.run_all

# 3) In a second terminal, launch the TypeScript React HMI (:5173)
cd web_dashboard && npm install && npm run dev
```

실제 OpenAI 또는 Gemini VLM을 연결하려면 `.env.example`을 `.env`로 복사해 `VLM_PROVIDER=openai` (또는 `gemini`)와 해당 API 키를 설정하면 됩니다. 키가 없어도 기본값(`VLM_PROVIDER=offline`)으로 MuJoCo 3D RGB 프레임의 픽셀 기반 비전 분석이 그대로 동작합니다.

### 2. Full ROS 2 Jazzy Docker Mode (`linux/arm64` / `x86_64`)

```bash
docker compose up --build
```

### 3. Tests & 12-Scenario Benchmark

```bash
# Run all unit & integration tests (SafetyGuard, MuJoCo, Boot Validator, FAISS RAG, gRPC/REST, ReAct E2E)
uv run pytest -v tests/

# Re-run the 12-scenario x 3-configuration ablation benchmark
uv run python eval/run_benchmark.py --mode offline --output eval/results/benchmark_report.md

# Typecheck and build the TypeScript React dashboard
cd web_dashboard && npm run typecheck && npm run build
```

---

## Engineering Notes & Known Limitations

실제 구현·검증 과정에서 발견하고 해결한 시스템 이슈와 현재 한계입니다.

- **물리 적분기 안정성**: 경량 `patrol_01`의 요(yaw) 관성 모멘트 대비 명시적 오일러(`Euler`) 속도 제어가 발산하는 문제를 확인해 MuJoCo의 무조건 안정 적분기(`implicitfast`)로 전환했습니다.
- **이기종 로봇 교착 해소**: `patrol_01`이 정찰 후 통로 입구에 정차해 있으면 뒤따르는 `amr_01`의 20Hz LiDAR 가드가 동료 로봇을 장애물로 감지해 급정지하는 현상을 실측으로 포착했고, 정찰 완료 후 `patrol_01`을 대기 구역으로 회수하는 교통 정리 단계를 추가했습니다.
- **오프스크린 렌더링 스레드 격리 및 캐시 동기화**: macOS OpenGL/CGL의 메인 스레드 제약을 지키기 위해 `MainThreadDispatcher`로 렌더링을 격리했고, 주행·회전 완료 직후 카메라 캐시를 즉시 갱신해 VLM이 회전 전 프레임을 읽는 경쟁 조건을 해소했습니다.
- **현재 한계 및 확장 방향**: 현재 VLM 오프라인 평가(`offline-pixel-vlm`)는 MuJoCo 3D 장면의 색상·LiDAR 특징에 맞춘 결정적 분석기이며, 실세계 비정형 환경에서는 `.env`로 OpenAI/Gemini VLM 또는 파인튜닝된 오픈 VLM(`Qwen2.5-VL` 등) 연결이 필요합니다. 또한 2D 평면 3-DOF 제어 모델 기반이므로 향후 Gazebo/Nav2 비용지도 및 실제 바퀴 슬립·동역학 모델로의 확장을 고려해 ROS 2 토픽 경계를 분리해 두었습니다.
