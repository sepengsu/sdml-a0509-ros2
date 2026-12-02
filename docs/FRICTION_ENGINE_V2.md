# A0509 마찰 물리 엔진 검증 v2

기존 모델과 `friction_diverse_v1`, `wide16_speed_sim_v1`은 읽기만 한다. 신규 결과의 기본 경로는 `H:\a0509-data\friction_engine_v2`이다. 전용 실행기는 `scripts/run_friction_validation.ps1`, 환경은 `.venv-friction`, 설정은 `scripts/friction_v2/config.json`이다. ROS/Docker 없이 네이티브 MuJoCo 3.2.7에서 실행한다.

## 1. 코드 분석과 감쇠 평가

원본 모델은 `src/doosan-robot2/dsr_description2/mujoco_models/a0509/a0509.xml`이다. 서브모듈 고정 커밋은 `c3c8c6122eddb26b69b190bb8de00e2a14f48940`이다. Git 이력상 아래 감쇠는 Doosan의 **2025-07-04, `7e6d640ea32d87b2f0f8f679b705762338662b40`** 모델 추가 커밋에서 들어왔다. 커밋 제목은 `Support m1509, m0617, h2515, a0509, a0912 and e0509 models in MuJoCo with ROS2. (#225)`이다. 실측 식별이나 단위별 보정 근거는 확인하지 못했다.

|항목|J1|J2|J3|J4|J5|J6|
|---|---:|---:|---:|---:|---:|---:|
|원본 감쇠 D₀ (Nm·s/rad)|800|800|800|600|600|600|
|원본 모터 토크 제한 (Nm)|194|194|163|50|50|50|
|감쇠만으로 제한 토크에 도달하는 속도 (deg/s)|13.894|13.894|11.674|4.775|4.775|4.775|

예를 들어 J4는 0.1 rad/s에서 감쇠 보상만 60 Nm로 모델의 50 Nm 제한을 넘는다. 따라서 이 감쇠는 운동 속도와 토크 여유를 크게 제한한다. 기존 수집의 채택된 111회 스냅샷에서는 감쇠 RMS가 약 `[41.87,37.75,27.15,14.44,13.92,13.09]` Nm, 감쇠를 제외한 RBD RMS가 약 `[0.02,32.56,13.18,1.29,2.00,0.003]` Nm였다. 여러 축에서 감쇠가 지배적이다. 그러나 **실제 A0509의 물리적 감쇠가 과대하다고 단정할 식별 근거는 부족하다. 원본 800/600을 변경하지 않는다.**

`-Analyze`는 실행 시점의 기존 완료 파일을 체크섬 검증한 뒤 축별 RMS·최대 감쇠 토크, RBD 토크, 실제 모터 토크, 제한 도달 비율을 다시 계산한다. 따라서 최신 수치는 `audit/model_analysis.json`, `audit/damping_joint_summary.csv`를 따른다. RBD는 기존 저장 inverse torque에서 D₀·dq를 빼서 복원하므로 원본 float32 저장 정밀도의 영향을 받는다. 기존 v1은 포화가 발생한 시도를 탈락시켰다. 채택 데이터에서 관측한 포화율 0은 선택된 데이터의 통계이며, 탈락 시도의 전체 포화율을 뜻하지 않는다.

근거: [고정된 원본 모델](https://github.com/DoosanRobotics/doosan-robot2/blob/c3c8c6122eddb26b69b190bb8de00e2a14f48940/dsr_description2/mujoco_models/a0509/a0509.xml), [MuJoCo 감쇠 정의](https://mujoco.readthedocs.io/en/3.2.7/XMLreference.html#body-joint-damping), [MuJoCo 운동 방정식](https://mujoco.readthedocs.io/en/3.2.7/computation/index.html).

## 2. 기존 15개 시나리오와 정답

원본 manifest는 `H:\a0509-data\training_datasets_2026-11-22\data\friction_diverse_v1\manifest.json`이다. 구성은 7개 도구·하중 조건 × T1–T16 × 3개 seed 궤적 변형 = **336청크, 1,317,456 관절 상태**다. 15개는 서로 다른 시뮬레이션 궤적 15개가 아니라 같은 상태마다 붙인 추가 토크 정답이다.

원본 생성기는 별도 `C:\Users\na062\Desktop\graduate\pkan-robot-modeling\src\model\collect_friction.py`에서 발견했다. 원문을 `scripts/friction_v2/reference_original.py`에 그대로 보관하고 해시를 검증한다. 이 스냅샷은 비교용 함수만 AST로 추출한다. 원본 전체 모듈의 외부 경로 접근이나 실행 진입점은 실행하지 않는다.

- 생성기 SHA-256: `ba62c3b72c1efbc6a3b3450e83eb6f88bbc641ec11475ff00d6640ec8878ae61`
- 정렬·축약 JSON 기준 원본 config SHA-256: `22c19b09b4d1c490eb979a3e6fa8177aa0ff62e91ad89edcc144216ccffd6aad`

시나리오는 Coulomb / Viscous / Stribeck / Asymmetric / LuGre형 × low / nominal / high다. 강도 s는 각각 **0.5 / 1 / 1.5**다.

|기본 계수|J1|J2|J3|J4|J5|J6|
|---|---:|---:|---:|---:|---:|---:|
|Fc (Nm)|0.4|0.35|0.25|0.15|0.12|0.08|
|B (Nm·s/rad)|1|0.875|0.625|0.375|0.3|0.2|

각 시나리오의 실제 계수는 Fcₛ=s·Fc, Bₛ=s·B다. 모든 축·강도의 실제 배열과 native/external 적용 위치를 `friction_parameters.json`에 펼쳐 기록한다. v2는 원본 비교를 위해 `legacy` 계수를 해시로 고정한다. 기존 계수를 변경하면 원본 재현 단계가 거부한다. 계수 변경 연구는 별도 검증 프로필과 새 버전으로 진행해야 한다.

추가 보상 토크 F(v)의 수식은 다음과 같다. 물리 엔진에 작용하는 마찰력은 −F다.

|계열|원본 추가 토크 정답|v2 물리 엔진 적용|
|---|---|---|
|Coulomb|`inverse(frictionloss=Fcₛ) − inverse(frictionloss=0)`|native `dof_frictionloss=Fcₛ`; 해석적 sign 토크를 더하지 않음|
|Viscous|Bₛ·v|native `dof_damping=D₀+Bₛ`; 별도 external 힘 0|
|Stribeck|`[Fcₛ+(1.5Fcₛ−Fcₛ)exp(−(|v|/0.08)²)]tanh(v/0.005)+Bₛv`|D₀ 유지, frictionloss=0, 전체 수식의 음수를 `qfrc_applied`로 적용|
|Asymmetric|`Fcₛ·r(v)·tanh(v/0.005)+0.5Bₛv`, r=1.25(v≥0), 0.75(v<0)|D₀ 유지, frictionloss=0, 전체 수식의 음수를 `qfrc_applied`로 적용|
|LuGre형|`120z + 0.1ż + 0.5Bₛv`|원본과 동일한 causal 상태 갱신 후 음수를 `qfrc_applied`로 적용|

LuGre형은 `g=[Fcₛ+(1.5Fcₛ−Fcₛ)exp(−(|v|/0.08)²)]/120`, `ż=v−|v|z/g`의 원본 지수 감쇠 갱신식을 재현한다. σ₀=120 Nm/rad, σ₁=0.1 Nm·s/rad는 강도에 따라 바꾸지 않는다. 원본의 **z(0)=0, t=0..452초, dt=0.1초 전체 이력**을 재생한 뒤 양 끝 30초를 잘라야 기존 정답과 일치한다. 잘린 30초부터 z=0으로 다시 시작하면 원본과 달라진다. `-Analyze`는 전체 이력과 336청크의 float32 상태를 검증하고, 성공한 경우에만 LuGre를 다음 단계에서 허용한다.

원본 변형 seed는 `20261119 + 1000×T번호 + trial번호`다. 진폭 0.015–0.03 rad, 주파수 0.12–0.35 Hz, 무작위 위상, sin⁴ 끝단 창을 사용하는 원본 변형을 그대로 재현한다. 원본 정답은 `tau_reference_nm + delta_friction_nm`이다. `tau_reference_nm`에는 이미 D₀ 감쇠가 있다. Coulomb은 native inverse 차이만 한 번 더했고, 추가적인 Fc·sign(v)를 다시 더한 흔적은 없다.

## 3. MuJoCo 힘 정의와 중복 방지

이 실험은 접촉 없는 단일 6축 팔을 다룬다. 접촉이 발생하면 실행을 중단한다.

```text
tau_RBD = M(q)·ddq + qfrc_bias
tau_RBD = tau_actuator + qfrc_passive + qfrc_constraint + qfrc_applied
qfrc_passive = −D·dq                 (이 모델의 관절 스프링은 0)
qfrc_inverse = tau_actuator + qfrc_applied
required_motor_inverse = qfrc_inverse − qfrc_applied
```

`frictionloss`는 건마찰 constraint다. `qfrc_passive`에 들어가는 damping과 구분해야 한다. `qfrc_inverse`에는 native damping과 native Coulomb 보상이 이미 반영된다. nonlinear external 마찰은 raw inverse에서 external 힘을 한 번 빼서 모터 요구 토크를 구한다. `tau_RBD`라는 이름으로 raw inverse를 저장하지 않는다.

`qfrc_additional_friction`은 D₀ 이외에 추가한 모든 힘의 합이다. 즉 추가 native damping + native dry constraint + external friction이다. 이 값은 모터 보상 토크와 부호가 반대다. 각 물리 항의 backend를 하나로 한정하고, 부호·힘 평형·inverse 모터 토크를 독립 검증한다.

## 4. 실행 단계와 고정 비교 조건

1. **Analyze:** 기존 모델 토크 통계, 전체 source 궤적/seed 재현, 전체 LuGre 이력 재현, 속도–마찰 곡선.
2. **Offline:** 336청크마다 기본 32개 상태를 일정 간격으로 선택한다. 총 10,752개의 동일한 q/dq/ddq에 대해 15조건 inverse를 비교한다. 원본 저장 reference/추가 정답, 추가 힘의 부호와 중복을 검사한다. `offline.samples_per_chunk=0`은 모든 상태 검사지만 새 config/결과 버전이 필요하다. 이 단계 결과는 실제 시간 적분 데이터가 아니다.
3. **Pilot:** bare_p0/T15의 첫 30초를 baseline+15조건, 총 16회 실제 `mj_step`으로 실행한다. 30초 pilot은 전체 궤적이나 전체 도구 조합 검증을 대체하지 않으며 `training_ready=false`다.
4. **Collect:** 7조건 × T1–T16 × (baseline+15조건) = **1,792회** 실제 폐루프 시뮬레이션. 각 궤적 452초, timestep 0.002초, 저장 100 Hz. seed 반복을 복제하지 않으며 nominal T1–T16을 재사용한다. 기존 3개 변형은 Offline 재현에만 사용한다.
5. **Report/Status:** 완료 파일 체크섬을 재검증하고 비교 그림·CSV 또는 현황을 만든다.

컨트롤러는 baseline 모델의 inverse feedforward + Kp=150 Nm/rad, Kd=20 Nm·s/rad다. Feedforward는 100 Hz에서 계산 후 500 Hz 제어에 선형 보간한다. 원본 position actuator를 새 결과의 torque motor로 변환하고 토크 제한은 유지한다. **조건에 따라 추가 마찰 feedforward를 보상하거나 목표 속도를 자동으로 낮추지 않는다.** 모든 마찰 조건이 같은 목표 궤적, 1.0배 속도, 같은 제어기를 공유하므로 실제 상태와 추종 오차가 마찰에 따라 달라질 수 있다. 원본 모델 XML을 편집하지 않고 조건별 파생 XML을 결과 폴더에 저장한다.

Dynamic LuGre는 실제 dq에서 0.002초마다 상태를 한 번만 갱신한다. forward/inverse를 호출할 때 재차 갱신하지 않는다. 원본 dt=0.1초와 다르고, 실제 궤적도 달라지므로 Dynamic 토크가 합성 정답과 정확히 같아야 하는 것은 아니다. 같은 상태·같은 원본 이력의 일치는 Offline에서 확인한다.

품질 기준은 전체 물리 step 최대 추종 오차 ≤0.05 rad, 축별 저장 sample 추종 RMSE ≤0.02 rad, 토크 명령 포화 비율 0이다. 포화율은 저장 시점만이 아니라 **모든 500 Hz 제어 step의 제한 전 명령**으로 계산한다. 원본 planning 가속도 한계는 실측 하드웨어 한계로 확인되지 않았으므로 실제 qacc를 그대로 기록하고 초과 여부를 표시한다. 실제 q/dq 제한, 비정상 값, 접촉, MuJoCo 수치 경고는 실행 실패로 처리한다.

품질 기준에 실패하더라도 정상적으로 적분을 마친 경우 진단 자료와 `quality_pass=false`를 저장하고 명령은 실패 코드로 종료한다. 학습 데이터로 자동 승인하지 않는다. 전체 1,792회가 완료되고 모든 품질 기준을 통과한 경우에만 전체 summary의 `training_ready=true`가 된다.

## 5. 저장 데이터와 재현 정보

```text
friction_engine_v2/
  experiment.json                 # 코드/모델/원본 manifest 해시와 config
  friction_parameters.json        # baseline + 실제 15조건 계수
  audit/                          # 분석, 축별 토크 통계, 원본 이력 재현 증거
  offline/Tn/condition/trial_n/    # 같은 상태 inverse 비교 NPZ + metadata
  models/condition/               # 원본을 보존한 파생 motor/scenario XML
  reference/condition/Tn/         # 모든 조건이 공유하는 목표 및 baseline FF
  pilot/condition/Tn/scenario/    # 30초 실제 적분 NPZ/CSV + metadata
  dynamic/condition/Tn/scenario/  # 전체 궤적 실제 적분 NPZ/CSV + metadata
  figures/                        # 그림과 근거 CSV/NPZ
  logs/                           # 독립 worker 로그
  progress.json                   # 진행 현황 및 worker 최대 메모리
```

Dynamic NPZ에는 실제 `q`, `dq`, `ddq`, 목표 q/dq/ddq, `tau_actuator_nm`, 순수 `tau_rbd_nm`, raw `qfrc_inverse`, 보정된 `required_motor_inverse_nm`, `qfrc_passive`, `qfrc_constraint`, native dry force, external friction, 전체 추가 마찰력, 배경/추가 감쇠, 제한 전 제어 명령, 포화 여부, LuGre z/ż, 힘 평형 잔차, 시각을 저장한다. 학습용 `features`는 실제 q/dq/ddq 18개 + tool one-hot 3개 + payload 1개 =22개다. CSV는 핵심 실제 상태와 힘을 100 Hz로 기록하며 목표 dq/ddq는 NPZ에서 확인할 수 있다.

metadata에는 모델 XML SHA-256, 시나리오 계수, timestep, 제어기, seed, 초기 상태, 샘플 수, 물리 step 수, 추종 RMSE, 전체 step 포화율, 관측 최대 가속도, 힘 평형 잔차, 데이터 체크섬을 저장한다. 현재 noise는 없고 seed가 달라도 임의 반복을 새 데이터로 만들지 않는다. 생성 토크는 시뮬레이션 값이며 실로봇 센서 토크가 아니다.

주요 그림은 `background_damping_vs_rbd.png`, `friction_velocity_curves.png`, 5계열×3강도 속도 곡선, `offline_vs_legacy.png`, `dynamic_torque_and_tracking.png`, `observed_force_components.png`다. 속도 곡선은 고정 q의 Offline 특성 곡선이며 실제 rollout으로 표시하지 않는다. Dynamic 비교는 baseline과 실제 상태 차이까지 포함하므로 순수 마찰 효과의 확인에는 Offline 비교를 함께 사용한다.

## 6. PowerShell 실행

Windows PowerShell 5.1과 PowerShell 7에서 실행할 수 있다. Python 실행 파일로 환경을 직접 선택하므로 activate나 전역 실행 정책 변경은 필요하지 않다. 이전의 `python -c` 따옴표 전달 문제를 피하기 위해 환경 검사는 별도 `.py` 파일을 사용한다.

```powershell
Set-Location 'C:\Users\na062\Desktop\graduate\sdml-a0509-ros2'
$ErrorActionPreference = 'Stop'

# 새 전용 환경 설치: numpy 1.26.4 / mujoco 3.2.7 / psutil 7.0.0 / matplotlib 3.9.4
.\scripts\run_friction_validation.ps1 -Setup

# 최초 실행 순서. 완료된 버전에서는 해당 검증 결과를 재사용할 수 있습니다.
.\scripts\run_friction_validation.ps1 -Analyze -DataRoot 'H:\a0509-data'
.\scripts\run_friction_validation.ps1 -Offline -DataRoot 'H:\a0509-data'
.\scripts\run_friction_validation.ps1 -Pilot -DataRoot 'H:\a0509-data'

# 첫 16개 대상 = bare_p0 / T1의 baseline + 15조건 전체 길이 실행
.\scripts\run_friction_validation.ps1 -Collect -DataRoot 'H:\a0509-data' -MaxJobs 16

# 전체 1,792회 수집/재개. 완료된 파일은 체크섬 검증 후 건너뜁니다.
# .\scripts\run_friction_validation.ps1 -Collect -DataRoot 'H:\a0509-data'

.\scripts\run_friction_validation.ps1 -Report -DataRoot 'H:\a0509-data'
.\scripts\run_friction_validation.ps1 -Status -DataRoot 'H:\a0509-data'
```

`-MaxJobs N`은 필터 후 대상 목록의 앞 N개를 선택한다. 완료 파일도 선택 범위에 포함되므로 같은 `-MaxJobs 16` 반복은 같은 첫 그룹을 검증/재개한다. 다음 그룹을 실행하려면 `-Conditions`/`-Trajectories`로 선택하거나 MaxJobs를 제거한다.

```powershell
.\scripts\run_friction_validation.ps1 -Collect -Conditions ag145_p05 -Trajectories T12
# 설정을 바꿀 때는 별도 JSON을 만들고 결과 이름도 바꿉니다.
# .\scripts\run_friction_validation.ps1 -Analyze -Config .\my_config.json -ResultsName friction_engine_v3
```

`.env`의 `A0509_DATA_ROOT`도 지원한다. 출력 버전은 코드·모델·원본 manifest·config 해시가 다르면 덮어쓰기를 거부한다. 설정 변경 후 기존 버전에 이어 쓰지 않는다. 원본 데이터 경로와 출력 경로가 겹치는 경우도 거부한다.

worker는 한 개씩 실행한다. 시작 시 Windows 여유 RAM 2 GiB 및 저장 공간 10 GiB 이상을 요구한다. 실행 중 worker private memory 2 GiB, 호스트 여유 RAM 1 GiB, worker 900초 제한을 감시하고 실패 시 자식 프로세스까지 종료한다. 연속 런타임 실패 3회 후 중지한다. 저장 공간은 각 worker 시작 시 확인한다. Dynamic/Pilot은 기존 수집기와 같은 Windows mutex를 사용해 동시에 실행되지 않는다. 중단 시 같은 명령으로 재개할 수 있으며, 완료되지 않은 partial 파일은 완료 데이터로 취급하지 않는다. 이 장치는 실패 영향을 줄이지만 모든 시스템 오류를 예방한다는 의미는 아니다.

첫 전체 T1 baseline의 CSV+NPZ는 약 73 MB였다. 전체 1,792회는 이 크기를 단순 적용하면 약 130 GB이며 실제 압축률·궤적에 따라 달라진다. 10 GiB는 각 worker 시작을 위한 하한이며 전체 실험의 필요 용량을 뜻하지 않는다.

## 7. 검증 범위

- 원본 336청크/1,317,456상태의 궤적·seed를 float32 bit exact로 재현했다.
- 원본 LuGre의 초기 상태·전체 이력을 복원하고 새 상태 갱신식과 원본 함수를 비교했다.
- Offline 10,752상태×15조건의 최대 원본 토크 차이는 약 2.98e-8 Nm, 중복/부호 항등식 잔차는 약 3.42e-14 Nm였다.
- 10개 자동 테스트는 native viscous/Coulomb 단일 적용, external inverse 보정, 16조건 순동역학 힘 평형, 원본 수식, LuGre 이력 및 중복 갱신 방지, 실제 mj_step 저장을 검사한다.
- 전체 matrix의 완료 여부와 최신 실제 적분 결과는 해당 버전의 `pilot/summary.json`, `dynamic/summary.json`, `figures/dynamic_scenario_summary.csv`를 따른다. Pilot 통과만으로 1,792회가 생성되었다고 판단하지 않는다.

최초 구현 검증의 축별 토크 수치와 실행 범위는 [검증 기록](FRICTION_ENGINE_V2_VALIDATION.md)에 기록했다.
