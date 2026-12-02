# PSFB-KAN 전체 + TCC1 총괄 보고서 재현

최종 결과: `H:/a0509-data/graduate/reports/PSFB_KAN_Total_Report_20261126_v02`

최종 PDF/Markdown/content는 `reports/publication_v02/`, 수치 근거는 `tables/`,
입력 해시는 `provenance/INPUT_AUDIT.json`, 전후 보존 검사는
`provenance/SOURCE_AUDIT_FINAL.json`, 최종 목록은 `RUN_MANIFEST.json`에 있다.
13개 그림 중8개는 원 표로 새로 그렸고5개는 원 S8의 검증된 그림을 읽기 전용 참조했다.

```powershell
cd 'C:\Users\na062\Desktop\graduate\sdml-a0509-ros2'
.\scripts\run_psfb_total_report.ps1 -Stage Status

# 완료 단계는 건너뛴다. 모델 학습/추가 Test 추론/시뮬레이션을 실행하지 않는다.
.\scripts\run_psfb_total_report.ps1
```

새 독립 출판을 생성하려면 이 소스 폴더를 `experiments` 바로 아래 새 이름으로 복사하고,
복사본 config.json의 output/run_id를 고유 H: 경로로 바꾼 뒤
`-SourceDirectory '<복사본 절대경로>'`로 실행한다. 기존 출판을 덮어쓰지 않는다.

- Prepare: SIM Python/NumPy/Matplotlib로8개 원 manifest·PDF·사용 표/JSON/그림 해시 검사,
  macro/pooled 분리 집계, 한글 본문·CSV·JSON·PNG/SVG 생성.
- Render: 출판 clarification을 별도 경로에 작성하고 bundled PDF Python/ReportLab으로
  한글 글꼴·연결 목차·outline을 포함한 PDF 생성. `-ReportPython`으로 경로 지정 가능.
- QA: Poppler로 모든 페이지 렌더, PyPDF/pdfplumber/Pillow 구조 검사.
  `-Poppler`로 실행파일을 지정할 수 있다. 시각 검토는 별도 기록한다.

기존8개 실행의 데이터를 다시 수집하거나 모델을 새로 평가하는 명령은 포함하지 않는다.
원 TCC1 학습 재현은 `scripts/run_experiment4_adaptation.ps1`의 별도 계약을 따른다.

첫 v01 미완성 authoring 출력은 S7 표에 없는 old_broad 항목의 빈 집계가 검출돼 보존했다.
S2의 static/history 필터도 분리했다. 최종 v02는 네 가지 실제 same-pool selection 설계만
집계한다. root의 첫 PDF 초안도 유지하며 publication_v02에서 모델 별칭과 경로 표기를
명확히 했다. 모든 원 실험 수치는 그대로다.

`finalize_report.py`는 시각 QA PASS가 있을 때 입력 재해시·소스 snapshot·출력 manifest를
생성한다. `register_report.py`는 완료된 문서 연결을 부모 research 인덱스에 추가한다.
후자의 외부 경로 쓰기는 환경 권한이 필요하다. 기존 항목을 보존하고 신규 실험 성과로
합산하지 않는다. Git commit/push는 수행하지 않는다.
