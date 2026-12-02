# 실행과 재현

원본/기존 모델을 보존한다. 현재 결과 root는 config.json의
`H:/a0509-data/graduate/benchmarks/PSFB-KAN/Experiment_04_TCC1_Adaptation_20261126`이다.
이번 사용자의 Experiment 4는 기존 EXP04(마찰) 번호와 별개다.

## Windows PowerShell

```powershell
cd 'C:\Users\na062\Desktop\graduate\sdml-a0509-ros2'

# 전체 순서: 검증/물리/pretraining/adaptation/분해/체크포인트 재개봉/시간/그래프/PDF/렌더 QA
.\scripts\run_experiment4_adaptation.ps1

# 진행 상태
.\scripts\run_experiment4_adaptation.ps1 -Stage Status

# 단계별
.\scripts\run_experiment4_adaptation.ps1 -Stage Prepare
.\scripts\run_experiment4_adaptation.ps1 -Stage Physics
.\scripts\run_experiment4_adaptation.ps1 -Stage Source
.\scripts\run_experiment4_adaptation.ps1 -Stage Smoke
.\scripts\run_experiment4_adaptation.ps1 -Stage Adapt
.\scripts\run_experiment4_adaptation.ps1 -Stage CleanSource
.\scripts\run_experiment4_adaptation.ps1 -Stage CleanAdapt
.\scripts\run_experiment4_adaptation.ps1 -Stage Components
.\scripts\run_experiment4_adaptation.ps1 -Stage Evaluate
.\scripts\run_experiment4_adaptation.ps1 -Stage IdentifiedComponents
.\scripts\run_experiment4_adaptation.ps1 -Stage Report
```

`-Stage Adapt -Condition 0 -Rep 0 -Budget 100`처럼 고정된 부분 케이스만 실행할 수도 있다.
완료된 adaptation checkpoint/JSON 케이스는 건너뛴다. 원본 데이터 수집은 다시 실행하지 않는다.
중단 시 이 PowerShell의 Ctrl+C로 현재 프로세스를 종료하고 같은 stage를 재실행한다.
이미 완성된 CSV/JSON/PDF는 덮어쓰지 않는다. 중간 오류의 `.partial` 파일은 완료로 세지 않는다.

## 새로운 독립 결과 폴더에 재현

완료된 결과나 source config를 덮어쓰지 않는다. `experiments` 바로 아래에 이번 소스 폴더를
새 이름으로 복사하고 **복사본** config.json의 `run_id`와 `output`만 고유 H: 경로로 바꾼다.
예: output=`H:/a0509-data/graduate/benchmarks/PSFB-KAN/Experiment_04_TCC1_Adaptation_repro01`.
그 다음 `-SourceDirectory '<복사한 소스 절대경로>'`로 실행한다. upstream 원본 모델/데이터는
같은 read-only 입력을 쓴다. 경로/환경은 실제 config에서 확인한다.

같은 공개 Test의 재현은 새 blind confirmation이 아니다. 새 연구 가설을 고르거나 설정을
바꿀 때는 이 Test 조회 이력을 인정하고 별도 봉인/독립 궤적을 설계해야 한다.
서로 다른 하드웨어/CUDA/라이브러리의 bitwise 재학습 일치는 보장하지 않는다.

## 환경

- SIM: 프로젝트 `.venv-friction`, Python3.12/MuJoCo3.2.7/NumPy1.26.4/Matplotlib.
- TORCH: `Desktop/dacon/blackbox/.venv`, Python3.12/Torch2.8.0+cu128/NumPy1.26.4.
- PIN: `graduate/Pinocchio/.venv/python.exe`, Python3.11/Pinocchio4.1.0/NumPy2.4.6.
  `Library/bin`을 PATH 앞에 추가해야 하며 wrapper가 처리한다.
- PDF: Codex bundled Python의 ReportLab/PyPDF/pdfplumber/Pillow/NumPy와 Poppler.
  wrapper의 `-ReportPython`/`-Poppler`로 실제 설치 경로를 지정할 수 있다.
- CPU4, BLAS1, GPU1; H: 전용 파생 데이터/모델/보고서. C: 대용량 fallback은 없다.

`test_contract.py`는 인과 history, support 분할, 기존1806weights 구조, QR-PSD 목적식 동등성을
검증한다. `evaluate.py`는 저장된 모든 가중치를 재개봉하고 원래 지표와의 일치를 검사한다.
PDF는 모든 페이지를 렌더해 `logs/pdf_qa_publication_v03`에 남기며 최종 시각 검수는 별도 기록한다.

## 산출물 해석

- `prepared/`, `physics/`: 원본에 덧쓰지 않은 파생 입력/회귀행렬. ALL은100Hz Train540,012행/조건.
- `source/`: source-only NN 및 기존 함수+old condition context의 초기화.
- `source_clean/`: 역사적 T15 노출을 제외한 primary PSFB 함수와 old context. 계보 감사 때문에 새로 학습했다.
- `jobs/`:7조건×6예산×3반복=126개 케이스, 각 케이스9개 모델 변형의 새 가중치.
- `jobs_clean/`: 동일126 support의 clean PSFB4변형. Primary는 원 케이스의 MLP/KAN/R2와 이 clean PSFB를 결합한다.
- `tables/`: pooled/condition/joint/trajectory metrics, costs, retention, 물성/함수/계수 분석.
- `analysis/`: 저장모델 재검증, 실제 물성 평가 전용 truth 연결, error arrays와 대표 예측.
- `figures/`: standalone PNG/SVG와 figure index.
- `reports/`: 한글 종합 보고서 Markdown/PDF 및 문서 content JSON.
  최종 PDF/Markdown/content와 그림은 `publication_v03/`에 있다. 첫 그림7의 겹친 label을
  범례로 고치고 M4의 별도 하중 추정10변수를 추가 집계했다. core52/전체62개이며
  PARAMETER_ACCOUNTING.csv가 최종 비용표다. 앞선 초안과 모든 평가 수치는 보존했다.
- `provenance/`: 입력 해시, 데이터/물리 PASS, 설정 및 source checkpoint 봉인.
- `logs/`: 실제 단계 로그와 오류/재개 이력, PDF QA.

R1의 TCC1 참 물성은 Oracle 검증에만 쓰며 R2/M1-M4 일반 적응에 주지 않는다.
기존 가중치에는 과거 source T15 노출 이력이 있어 `LEAKAGE_CORRECTION_KO.md`의 대조를 추가했다.
원 가중치 재사용 결과는 LEGACY_REUSE_RMSE.csv로 별도 보존하며 strict primary와 혼합하지 않는다.
M3/M4 fixed의 함수 가중치가 변하지 않는다는 것과 그 함수가 순수 강체 데이터에 유용하다는
것은 다른 명제다. R2가 충분한 결과도 그대로 보고한다. Git commit/push는 실행하지 않는다.
