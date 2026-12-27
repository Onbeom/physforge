# 구조와 확장 계획

## 층 나누기

```
GUI (physforge/gui, Tk+matplotlib)      ← 화면만. 엔진 함수를 부르고 결과를 그림
   │
CLI (physforge/cli.py)                  ← 같은 엔진을 명령줄에서
   │
core (physforge/core)                   ← 물리 종류와 무관한 공통 틀
   ├ case.py      조건 JSON (format physforge.case 1.0), 경로로 값 바꾸기
   ├ registry.py  PhysicsModule 인터페이스와 등록 (cfd / mechanical / motion)
   ├ workflow.py  프로젝트: 해석(시스템) 여러 개, 단계 상태, 단계 연결(공유)
   ├ batch.py     여러 조건 일괄 계산 (목록·값 바꾸기, 병렬 프로세스)
   └ identify.py  역계산: 측정(measurement) ↔ 앞 계산(forward: 내장 또는 바깥 프로그램) → 값 찾기(estimate) → 채택 판정
   │
physics/<모듈>                          ← 물리별 엔진
   ├ cfd: grid, fvm(이산화·선형해법), boundary, solver(SIMPLE/SIMPLEC), turbulence(SST),
   │      post(후처리), export(JSON/CSV), reference(검증 데이터), observe(역계산용 관측), module(템플릿·검사)
   ├ mechanical: mesher(상자·Netgen), elements(10절점 사면체), linear(해법·고유값), structure(받침·하중·진동·부착면), module
   └ motion: model(URDF·MJCF + 조건의 값 → MuJoCo), simulate(명령·지연·저항·관측), module
```

엔진(core, physics)은 tkinter/matplotlib를 가져오지 않습니다. GUI 없이 `python main.py run`으로 돌아갑니다.

## 새 물리 모듈 붙이기

1. `physforge/physics/<이름>/module.py`에 `PhysicsModule`을 상속한 클래스를 만들고 `register()`.
2. `default_case`, `templates`, `validate`(단계별 Issue), `build_mesh`, `solve`(monitor/should_stop 콜백),
   `export`, `summarize`, `residual_names`를 구현.
3. `sections`(단계마다 조건 파일의 어느 항목을 다루는지)와, 필요하면 `stage_labels`(단계의 다른 이름), `progress`(진행률)를 적습니다.
   항목이 바뀌면 그 단계부터 "다시 계산 필요"가 됩니다. 화면의 입력칸은 조건에서 저절로 만들어집니다 (`gui/case_forms.py`).
4. 역계산을 쓰려면 `parameters`(경로 → 값, 단위)와 `observe`(측정 구간 → 같은 열의 계산값)를 구현합니다.
   계산이 되지 않는 값에서는 `ArithmeticError`, 잘못된 측정에는 `CaseError`.
5. `available = True`이면 도구 상자·메뉴·CLI·일괄 계산·역계산·프로젝트 흐름도에 자동으로 나타납니다.
6. 단계 연결은 같은 종류의 해석끼리만 됩니다. 유체의 힘은 결과 파일로 구조의 하중(`flow`)이나 운동의 저항(`drag`)에 넣습니다.

## SimToReal을 위한 다음 단계 (제안 순서)

1. 시간에 따라 변하는 유동(비정상, 2차 시간 적분, PISO) — 로봇 운동과 연계하려면 필요
2. k-ε realizable, 잘린 셀(cut-cell) 또는 비정렬 격자
3. 속도: 대형 3D용 대수 다중격자(C++ 확장), 병렬 계산
4. Mechanical: 접촉, 큰 변형, 방향에 따라 다른 재료(3D 프린터)
5. Motion: 3D 그림과 움직임 보기
