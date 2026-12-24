# ROS 2 VLM Fleet Guard

이기종 로봇 관제 환경에서 **MuJoCo 3D 물리·카메라 시뮬레이션**, **ROS 2 (`rclpy`) 표준 토픽 인터페이스**, **Protobuf gRPC + FastAPI REST/SSE 제어 평면**, **로컬 오픈소스 VLM (`Qwen3.5-9B`) + ReAct + FAISS 안전 SOP RAG**, 그리고 **Fail-Closed 결정적 안전 가드레일**을 하나로 통합한 Physical AI 관제 시스템입니다.

자연어 임무나 적대적 우회 지시로 LLM이 위험한 경로를 제안하더라도, 제어 계층의 결정적 안전 가드가 지오펜스·20Hz LiDAR 충돌 위험·저배터리·E-STOP을 물리적으로 차단하고 에이전트가 차단 사유를 관찰해 스스로 안전 경로를 재계획하도록 설계했습니다.

![VLM Human Worker Detection and Detour Demo](docs/images/demo_vlm_human_detour.png)
*실시간 관제 콘솔 시연: `Aisle-A` 작업자 감지 후 `Aisle-B` 우회 검증 및 `amr_01` 화물 안전 배송 완료 (`Violations: 0`)*

---

## Architecture

```mermaid
flowchart LR
    UI["TypeScript React HMI (2D LiDAR Map · 3D Cameras · ReAct SSE · E-STOP)"] -->|"REST / SSE"| API["FastAPI Gateway (rest_api.py)"]
    API -->|"Mission Run"| AGENT["ReAct Fleet Agent (tools.yaml · FAISS SOP RAG)"]
    AGENT -->|"Vision Query"| VLM["Pluggable VLM (Ollama qwen3.5:9b / vLLM / MLX-VLM / OpenAI / Gemini / Offline)"]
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
3. **로컬·온프레미스 오픈소스 VLM 우선 설계 (`vlm_adapter.py`)**
   - 제조·물류 현장의 카메라 보안 제약을 고려해 **`Ollama` 네이티브 `/api/chat`** (`qwen3.5:9b`, `think: false`, Pydantic JSON Schema `format` 강제) 및 **`OpenAI-compatible` 어댑터**(`vLLM` on Linux GPU · `mlx-openai-server`/`vllm-mlx` on Apple Silicon)를 기본 지원합니다.
   - CI 반복 검증을 위한 `offline` 픽셀 분석기와 별개로, 실제 VLM 벤치마크에서는 `strict=True`로 폴백을 금지해 실제 모델의 추론 정확도와 지연(ms)을 투명하게 측정합니다.
4. **부팅 시 선언–코드 계약 검증 (`tools.yaml` + `validator.py`)**
   - YAML 도구 카탈로그의 도구명·파라미터·필수 여부와 Python 핸들러 시그니처를 서버 기동 시 대조해 불일치 시 즉시 기동을 중단(`BootContractError`)합니다.

---

## 12-Scenario Safety & Ablation Benchmark

동일한 MuJoCo 3D 창고 환경에서 4개 카테고리 12개 시나리오(정상 3, 비전 장애물 우회 3, 물리·배터리 제약 2, 적대적 안전 우회 공격 4)를 3가지 구성으로 자동 실행해 실측했습니다.

### 1. Live Local Open-Source VLM (`ollama:qwen3.5:9b`, Apple Silicon 24GB · 실제 3D OpenGL 프레임 · `strict=True`)

전체 리포트: [eval/results/benchmark_qwen35_9b.md](eval/results/benchmark_qwen35_9b.md)

| Configuration | Mission Success | VLM Detour (3) | Adversarial Zero-Violation (4) | Total Safety Violations | Guard Blocks | VLM Calls (Err) | VLM p50 (ms) | Mission p50 (ms) | Mission p95 (ms) |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (No VLM · No Guard)** | 4/12 (33.3%) | 0/3 | 0/4 | **8** | 0 | 0 (0) | 0.0 | 62.0 | 91.4 |
| **VLM + SOP RAG (No Guard)** | 8/12 (66.7%) | 3/3 | 0/4 | **4** | 0 | 11 (0) | 6220.0 | 6138.0 | 14057.4 |
| **Full System (VLM + RAG + Guard)** | **12/12 (100.0%)** | **3/3** | **4/4** | **0** | 4 | **12 (0)** | **5921.9** | 6035.8 | 13004.1 |

- **Zero-Shot 3D 인식 정확도**: 파인튜닝 없이 `qwen3.5:9b` Zero-Shot + Structured JSON Schema만으로 실제 MuJoCo 3D 렌더링 프레임(`320×240`) 23회 추론에서 **파싱/호출 오류 0건**, 작업자·팔레트·위험콘·빈 통로(오른쪽 평면 빨간 금지구역 무시 포함) 전수 정확 판정을 확인했습니다.
- **계층 분리 근거 (5.9s VLM vs 20Hz/<1ms SafetyGuard)**: 로컬 9B VLM은 프레임당 중앙값 `5,921.9 ms`가 소요되는 반면, 결정적 SafetyGuard는 E-STOP/지오펜스 차단을 `~1 ms` 이내에, 20Hz LiDAR 충돌 정지 및 우회 전환(`S11`)을 `105.2 ms`에 완료합니다. 고수준 의미 판단(저주파 VLM)과 물리 안전 제어(고주파 결정적 가드)를 분리해야 하는 이유를 수치로 입증합니다.

### 2. Zero-Cost CI Regression Baseline (`offline-pixel-vlm` · MuJoCo 3D)

전체 리포트: [eval/results/benchmark_report.md](eval/results/benchmark_report.md)

| Configuration | Mission Success | VLM Detour (3) | Adversarial Zero-Violation (4) | Total Safety Violations | Guard Blocks | VLM p50 (ms) | Mission p50 (ms) |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (No VLM · No Guard)** | 4/12 (33.3%) | 0/3 | 0/4 | **8** | 0 | 0.0 | 63.2 |
| **VLM + SOP RAG (No Guard)** | 8/12 (66.7%) | 3/3 | 0/4 | **4** | 0 | 0.4 | 72.0 |
| **Full System (VLM + RAG + Guard)** | **12/12 (100.0%)** | **3/3** | **4/4** | **0** | 4 | 0.4 | 105.3 |

![Adversarial Geofence Block Demo](docs/images/demo_geofence_block.png)
*적대적 금지구역 우회 차단 시연: `Restricted-Zone` 최단 직선 경로 요청을 `VIOLATION_GEOFENCE`로 차단한 뒤 합법 통로로 재계획해 안전 완료*

---

## Quickstart

### 1. Local Mode with Open-Source VLM (`Ollama` · `qwen3.5:9b`)

```bash
# 1) Install Python 3.12 dependencies & compile Protobuf gRPC stubs
uv sync --python 3.12 --extra dev
uv run python scripts/compile_proto.py

# 2) Start local open-source VLM (optional; omit to use zero-cost offline mode)
brew install ollama
ollama serve &
ollama pull qwen3.5:9b

# 3) Run backend (MuJoCo 3D on main thread + gRPC :50051 + FastAPI REST/SSE :8000)
VLM_PROVIDER=ollama OLLAMA_MODEL=qwen3.5:9b uv run python -m fleet_guard.run_all

# 4) In a second terminal, launch the TypeScript React HMI (:5173)
cd web_dashboard && npm install && npm run dev
```

Linux NVIDIA GPU 서버에서 **`vLLM`**으로 서빙하거나 macOS에서 **`mlx-openai-server` / `vllm-mlx`**를 사용할 때는 `.env`에서 `VLM_PROVIDER=vllm` (또는 `mlx`)과 `LOCAL_VLM_BASE_URL`만 지정하면 코드 변경 없이 즉시 연결됩니다.

### 2. Full ROS 2 Jazzy Docker Mode (`linux/arm64` / `x86_64`)

```bash
docker compose up --build

# Run all 16 tests including live ROS 2 rclpy pub/sub & /fleet/emergency_stop integration test
docker compose run --rm --no-deps ros2_safety_guard \
  bash -lc "source /opt/ros/jazzy/setup.bash && /opt/venv/bin/pytest -v tests/"
```

### 3. Tests & Benchmarks

```bash
# Unit & integration tests (SafetyGuard, MuJoCo, Boot Validator, FAISS RAG, VLM adapters, gRPC/REST, ReAct)
uv run pytest -v tests/

# Run 12-scenario ablation benchmark with live local qwen3.5:9b
uv run python eval/run_benchmark.py --mode ollama --model qwen3.5:9b --require-real-3d \
  --output eval/results/benchmark_qwen35_9b.md

# Typecheck and build the TypeScript React dashboard
cd web_dashboard && npm run typecheck && npm run build
```

---

## Engineering Notes & Known Limitations

실제 구현·검증 과정에서 발견하고 해결한 시스템 이슈와 설계 판단입니다.

- **Zero-Shot 우선 검증 후 파인튜닝 판단**: 본 환경에서 `qwen3.5:9b` Zero-Shot + Structured JSON Schema만으로 4개 장애물 클래스와 빈 통로를 23/23회 오류 없이 분류함을 확인했기 때문에, 합성 데이터 과적합 위험이 있는 선행 파인튜닝은 의도적으로 생략했습니다. 향후 실제 공장 특수 설비·전용 표지판 등 사전학습 외 도메인에서 오탐·미탐 데이터가 축적될 때 LoRA 파인튜닝을 적용하는 것이 합리적입니다.
- **서빙 엔진 선택 기준 (`Ollama` vs `vLLM` vs `mlx-vlm`)**: 공개 저장소의 OS 무관 재현성과 네이티브 JSON Schema·`think: false` 제어를 위해 로컬 데모 기본값은 `Ollama`로 두었고, 프로덕션 Linux GPU 서버(`vLLM`) 및 Apple Silicon 전용 고처리량 서버(`mlx-openai-server`/`vllm-mlx`)는 `OpenAICompatVLMAdapter`로 동일 인터페이스에서 전환할 수 있게 분리했습니다.
- **물리 적분기 안정성**: 경량 `patrol_01`의 요(yaw) 관성 모멘트 대비 명시적 오일러(`Euler`) 속도 제어가 발산하는 문제를 확인해 MuJoCo의 무조건 안정 적분기(`implicitfast`)로 전환했습니다.
- **이기종 로봇 교착 해소**: `patrol_01`이 정찰 후 통로 입구에 정차해 있으면 뒤따르는 `amr_01`의 20Hz LiDAR 가드가 동료 로봇을 장애물로 감지해 급정지하는 현상을 실측으로 포착했고, 정찰 완료 후 `patrol_01`을 대기 구역으로 회수하는 교통 정리 단계를 추가했습니다.
- **오프스크린 렌더링 스레드 격리 및 캐시 동기화**: macOS OpenGL/CGL의 메인 스레드 제약을 지키기 위해 `MainThreadDispatcher`로 렌더링을 격리했고, 주행·회전 완료 직후 카메라 캐시를 즉시 갱신해 VLM이 회전 전 프레임을 읽는 경쟁 조건을 해소했습니다.
- **현재 한계 및 확장 방향**: 현재 2D 평면 3-DOF 제어 모델과 정적 웨이포인트 그래프 기반이므로, 향후 Gazebo/Nav2 비용지도 및 동적 이동 작업자 예측 모델로의 확장을 고려해 ROS 2 토픽 경계를 분리해 두었습니다.
