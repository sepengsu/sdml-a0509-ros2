# Experiment 4 — Unseen End-effector Configuration Adaptation

이 수집은 **Wide16 v3**의 T1–T16 관절 목표를 유지하고 TCC1 조립체를 추가한다.
사용자가 지정한 Experiment 4이며, 상위 연구 문서의 과거 `EXP04=마찰`과는
다른 분류다. 기계 판독 키는 `exp4_tcc1_wide16`이다. 적응 학습은 수행하지 않는다.

## 조건과 수집 수

| 기존 조건 | 신규 조건 | 그리퍼 | 페이로드 (kg) | 추가 공칭 질량 (kg) |
| --- | --- | --- | ---: | ---: |
| bare_p0 | tcc1_master_p0 | 없음 (Master만 장착) | 0 | 0.448 |
| ag145_p0 | tcc1_ag145_p0 | AG145 | 0 | 0.593 |
| ag145_p05 | tcc1_ag145_p05 | AG145 | 0.5 | 0.593 |
| ag145_p10 | tcc1_ag145_p10 | AG145 | 1.0 | 0.593 |
| mdpg_p0 | tcc1_mdpg_p0 | mDPG | 0 | 0.593 |
| mdpg_p05 | tcc1_mdpg_p05 | mDPG | 0.5 | 0.593 |
| mdpg_p10 | tcc1_mdpg_p10 | mDPG | 1.0 | 0.593 |

기본은 신규 7조건 × 16궤적 × 1회 = **112 trials / 5,062,512행**이다.
`-IncludeBaseline`은 14조건 × 16궤적 = **224 trials / 10,125,024행**을 새
폴더에 수집한다. 기존 112개 파일을 수정하거나 기존 폴더에 덮어쓰지 않는다.
두 범위의 기본 ResultsName은 서로 다르다. 같은 run의 범위 변경은 거부한다.

## 유지하는 수집 계약

- `wide16_trajectory.generate_wide()`를 그대로 사용: 450초 운동 + 시작/끝 각 1초,
  100Hz, 45,201행. 목표 q/dq/ddq, 위상, amplitude, envelope, split은 그대로다.
- `grid_simulation.collect_batch()`를 재사용: 4×4 배치, 2.5m 간격,
  2ms 물리 적분, 기존 위치 servo + inverse-dynamics feedforward + PD
  (`Kp=150 Nm/rad`, `Kd=20 Nm·s/rad`), 기존 토크 제한.
- 기존 MJCF의 중력, solver, integrator, joint/actuator 설정, damping,
  frictionloss와 payload 설정을 유지한다. 모터 actuator로 교체하거나 궤적을 느리게
  만드는 fallback은 없다. 기준 mDPG mount는 기존 CAD 중심 시뮬레이션 fixture `(0,0,0)`이다.
- TCC1은 공유 YAML의 `dynamics` 모드다. Rack은 꺼져 있다. 부품의 질량/CoM/관성은
  제조사 공칭 질량과 CAD 기반 추정치이며 실측값이 아니다. 미확보 accessory는 제외된다.
- `dynamics.csv`, `trajectory.csv`, `waypoints.csv`, `metadata.json`, 공유 ROS2
  sqlite3 bag과 `/clock`, `/joint_states`, `/target_joint_states`를 유지한다.
  기존 Wide16과 같이 개별 plot/trajectory.json은 만들지 않는다.

**초기화 보정:** 기존 코드의 sample 0은 qpos만 놓고 중력 보상 없이 기록했다.
Experiment 4는 첫 목표 q/dq에서 inverse dynamics로 effort를 먼저 맞춰 첫 행의
불필요한 가속도를 제거한다. 이후 제어 루프는 동일하다. 이 차이는 metadata와
preflight에 기록한다. 기존 데이터의 첫 행은 수정하지 않는다.

## 전체 수집 전 검증

1. 보관된 Wide16 manifest/NPZ 해시, 112개 그룹, 원본 45,201행 표기, split을 검사한다.
2. 보관된 **4Hz float32 actual 상태/토크 202,608행**을 현재 baseline 모델의
   inverse dynamics와 대조한다 (`2e-3 Nm` 허용). 각 상태의 q도 100Hz 원형
   generator의 해당 샘플과 대조한다 (`0.05 rad` 추종 허용).
3. 선택한 모든 조건 × T1–T16의 **모든 100Hz 계획 샘플**에서 관절 제한,
   접촉, inverse torque margin(한계의 95% 미만)을 검사한다.
4. 질량 증가, CoM/관성 finite, 양의 principal moments와 삼각부등식,
   기존 actuator/joint/물리 옵션 동일성을 확인한다.
5. `tau_inverse = M*ddq + gravity + coriolis - passive - constraint`를 대조한다
   (`1e-6 Nm`). 수동 damping을 강체 중력/관성 토크와 혼동하지 않는다.
   성분별 값은 `validation/preflight_*/dynamics_components.csv`에 10초 간격과
   마지막 샘플을 저장하며, 식의 정합성 검사는 모든 계획 샘플에서 수행한다.
6. 조건마다 T1/T13/T14/T16의 첫 1초 실제 제어 smoke test로 초기화와
   실제 상태에서의 토크 정합성을 확인한다. 이후 본 수집에서도 모든 저장 샘플을 검사한다.

현재 보관본에는 원본 100Hz CSV/metadata/bag 자체가 없다. 따라서 원본 파일의
바이트 동일성은 검증했다고 주장하지 않는다. 원본 generator, 보관본의 profile/행수,
모든 보관 actual 상태/토크 대조로 연결한다. 단순히 데이터 해시가 일치한다는 사실과
물리 재현 검증 결과를 구분한다.

`qfrc_actuator`는 기존 위치 servo의 effort다. 전체 제어 effort는
**`qfrc_actuator + qfrc_applied`**이며, 이것을 실제 q/dq/ddq의 `qfrc_inverse`와
비교한다. 이 값들은 시뮬레이션 값이다. `tau_reference`와 real motor sensor를
동일시하지 않는다. 실제 수집의 tracking ≤0.05rad, torque saturation 0,
contact 0, 관절 위치/속도/가속도 제한, 토크 수지 모두 통과해야 publish된다.

## Windows PowerShell 실행

Docker Desktop의 Linux 엔진과 ROS2 Humble 이미지
`sdml-doosan-robot-ros-control:latest`를 사용한다. 기존 로컬 Linux MuJoCo 의존성이
있으면 읽기 전용으로 재사용한다. 없으면 `-Setup`으로 H:의 별도 runtime에 설치한다.
실행 단계의 컨테이너는 네트워크가 차단되고 robot 서비스는 시작하지 않는다.

```powershell
# 계획만 표시 (데이터 생성 없음)
.\scripts\run_experiment4_tcc1.ps1 -Plan

# 필요한 환경이 없을 때만
.\scripts\run_experiment4_tcc1.ps1 -Setup

# 기본: 사전 검증 → 신규 112개 수집. 중단 후 같은 명령으로 재개
.\scripts\run_experiment4_tcc1.ps1

# 단계별 실행
.\scripts\run_experiment4_tcc1.ps1 -Preflight
.\scripts\run_experiment4_tcc1.ps1 -Collect
.\scripts\run_experiment4_tcc1.ps1 -Status
.\scripts\run_experiment4_tcc1.ps1 -Stop

# 원할 때 전체 224개를 별도 폴더에 수집
.\scripts\run_experiment4_tcc1.ps1 -IncludeBaseline
```

`-DataRoot`, `-ReferenceRoot`, `-ResultsName`, `-DependenciesPath`, `-Image`,
`-MemoryGb`, `-Workers`를 지정할 수 있다. 기본은 독립 조건 두 개를 병렬로 수집하며,
`-Workers 1`로 순차 실행할 수 있다. 두 worker는 전체 6GiB/4CPU 제한을 공유한다.
기본 저장 위치:

```text
H:/a0509-data/graduate/datasets/experiment4_unseen_end_effector/
  exp4_tcc1_wide16_new112_v02/
    experiment.json
    preflight_report.json
    manifest.json, progress.json, workers/<condition>.json
    simulation/T1..T16/<condition>/trial_001/
      trajectory.csv, waypoints.csv, dynamics.csv, metadata.json, completion.json
    attempts/<condition>/<unique_attempt>/bags/...
    validation/preflight_<unique_attempt>/...
    logs/...
```

## 진행률, 재개, 보존

PowerShell은 `Write-Progress`로 조건/샘플/완료 trial 수를 표시한다.
`docker logs -f a0509-exp4-exp4_tcc1_wide16_new112_v02`도 사용할 수 있다.
`-Status`는 현재 파일의 진행률을 요약한다. 수집·재개 시에는 완료 artifact 해시를
확인하고, 끝난 trial은 건너뛴다. 잘린 CSV나 잘못된 해시를 완료로 인정하지 않는다.
검증된 한 trial을 publish할 때 completion proof까지 한 디렉터리 rename으로 반영한다.
중단된 시도는 `attempts/`에 남기고 새 시도에서 미완료 궤적만 다시 실행한다.
각 조건은 새 Python 프로세스에서 실행하므로 MuJoCo/recorder 메모리가 누적되지 않는다.
worker별 진행 파일과 출력 경로를 분리하며 한 worker가 실패하면 다른 worker도
중지하고 미완료 시도를 보존한다. Ctrl+C 또는 `-Stop` 후 같은 명령으로 재개한다.

소스/설정/mesh/보관본/runtime/범위가 바뀌면 같은 ResultsName 재개를 거부한다.
이 경우 새 ResultsName을 사용한다. 기존 데이터, 완료된 trial, 실패한 attempt를
삭제하거나 덮어쓰는 옵션은 없다. SHA256은 chunk 단위로 계산한다.
112개 기준 저장 공간 예상은 15–25GiB이며, 매 scene 시작 전 최소 10GiB 여유를 검사한다.
Docker는 기본 최대 6GiB RAM, 4CPU, 추가 swap 없음으로 제한한다.
실제 소요 시간은 host 성능과 H: 저장 장치 속도에 따라 달라진다.

Git commit/push는 실행하지 않는다.
