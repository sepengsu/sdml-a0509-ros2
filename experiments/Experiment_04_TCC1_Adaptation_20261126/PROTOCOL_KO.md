# Experiment 4 - TCC1 적응 사전 계약

기존 Wide16 7조건과 신규 TCC1 7조건의 T1-T16을 사용한다. 이 사용자의 Experiment 4는
기존 연구 번호 EXP04(마찰)와 별개다. 원본/기존 checkpoint는 read-only이고 신규 TCC1은
사전 학습에 포함하지 않는다. 적응 성능/우수성은 결과 전에 가정하지 않는다.

원본 Wide16 100Hz 파일은 현재 없고 4Hz float32 파생본/manifest가 있다. 신규 112개는
100Hz 5,062,512행이다. 전체 신규 CSV/해시/시간축/목표/finite/토크를 감사한다.
비교 평가는 공통 4Hz 시간축, 첫 2초 제외다. Few-shot은 신규 **100Hz Train** 중
같은 중첩 block 표본 N10/50/100/500/1000을 쓰며 ALL은 첫 2초 제외 모든 Train 행이다.
T1-T12 Train/T13-T14 Val/T15-T16 Test를 유지한다. Test는 모델 선택/적응에 사용하지 않는다.
과거 가중치가 본 legacy T번호와 Wide16의 T번호를 같은 궤적이라고 간주하지 않는다.

모든 학습군은 최신 PSFB-KAN과 동일한 공통 **Bare nominal RBD + 알려진 기존 damping**을
사용한다(R0). R0는 그리퍼/TCC1이 없는 공통 기준이다. 기존 그리퍼만 반영한 configured
RBD도 별도 진단으로 제공한다. R1은 실제 생성 모델의 공칭 물성을 이용한 Oracle RBD이며
일반 적응 모델에 이 물성 정답을 주지 않는다. R2는 generic flange 10개 총 장착물 inertial
parameter를 관측 torque만으로 PSD 식별한다. 질량/CoM/관성의 참값은 평가 전용이다.

M1/M2는 기존 22입력 MLP22-30-30-6 / KAN22-8-6(각1806 weights) 원본 구현을 재사용한다.
호환 저장 가중치가 없으므로 기존 Wide16 Train만으로 source pretraining을 수행한다.
source normalization과 residual target은 동일하다. 신규 TCC1 종류/참 질량/CoM/관성은 입력하지
않고 기존 tool one-hot와 기존 payload annotation만 사용한다. Full FT와 최종층 ridge 적응을 비교한다.

M3는 기존 KAN history21-8-5/10062 weights를 해시 확인 후 그대로 재사용한다. M4는 같은 base와
최신 LM-spline shared reuse/추가156 weights를 재사용한다. θ10 + signed coefficient30/42를
관측 support에서 식별한다. M4의 static load는 같은 support에서 R2로 추정한 θ로 계산하고 고정한다.
공통 함수 고정과 모든 함수 weight FT를 비교한다. 정규화/RMS는 source 값으로 고정한다.
모든 신규 조건/예산은 동일 source checkpoint와 해당 기존조건의 source coefficient에서 다시 시작한다.
순차 적응이나 앞선 조건의 가중치 누적은 없다.

source pretraining3000 updates/batch1024/lr.003, source Val로 checkpoint 선택.
target FT300 updates/lr.001, ALL은 적어도 한 전체 pass가 되도록 update 수를 늘린다.
target Val/Test로 early stopping/하이퍼파라미터 선정은 없다. 3 paired repetitions
(source seed11/29/47, support seed401/409/419), 모든 모델의 support/test는 동일하다.
PSD는 기존 S2 barrier와 KKT 기준을 그대로 재사용하고 QR 압축 objective 동등성을 검증한다.
실패/비수렴도 보존한다. 기존 함수 학습의 추가 과거 source 데이터 비용과 신규 source 학습 비용을 구별한다.

Retention은 adaptation 가중치와 기존 조건 context를 사용해 기존 7조건 Test에서 측정한다.
frozen function+새 context가 구조적으로 보존되는 것은 일반적인 망각 억제 우위로 주장하지 않는다.
old RMSE가 0에 가까우면 비율의 불안정성을 밝히고 absolute forgetting도 함께 제공한다.

RMSE/MAE/P95/max, 관절/조건/궤적별, seed 평균/표준편차, 파라미터 수, 실제 fit/inference 시간을
제공한다. 데이터 검증 중의 Test 조회는 무결성/Oracle 정합성 검사에만 쓰고, 과학적 Test 평가는
source/설정 봉인 뒤 수행한다. 순수 강체 변화에서 R2가 충분하면 그 결과를 주 결론에 명시한다.
bounded run cap4h/storage20GB, CPU4, GPU1. Smoke 후 예상 비용을 기록하고 범위를 임의 확대하지 않는다.
기존 데이터/모델을 수정·삭제하지 않고 GitHub에 push하지 않는다.
