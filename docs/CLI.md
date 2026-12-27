# 명령줄 사용법 (화면 없이 계산)

계산 엔진은 화면과 분리되어 있어 명령줄에서 그대로 돌아갑니다.

| 설치 방식 | 실행 파일 |
|---|---|
| 설치 프로그램 / 압축본 | 설치 폴더의 `PhysForgeCLI.exe` (시작 메뉴 "PhysForge 명령줄"이 이 폴더를 엽니다) |
| 소스 | `python main.py` |

아래 예에서는 `PhysForgeCLI` 대신 `python main.py`를 써도 같습니다.

## 명령

| 명령 | 하는 일 |
|---|---|
| `PhysForgeCLI templates` | 예제 목록 |
| `PhysForgeCLI new <예제> -o <파일.json>` | 예제 조건 파일 만들기 (이름은 `templates` 로 봅니다) |
| `PhysForgeCLI validate <파일.json>` | 조건 검사 (오류가 있으면 종료 코드 2) |
| `PhysForgeCLI run <파일.json> [-o 폴더] [--formats json,csv,vtu] [--max-iter N] [--every N] [-q]` | 계산하고 결과 내보내기 (`vtu` 는 구조만) |
| `PhysForgeCLI batch <파일…> [-o 폴더] [-j 동시수] [--formats json,csv]` | 여러 조건 (조건 파일들 또는 배치 파일) |
| `PhysForgeCLI identify <파일.json> -o <폴더> [-j 동시수] [--resume] [--progress text\|jsonl]` | 역계산: 잰 결과와 맞는 값 찾기. `--describe` 는 찾을 수 있는 값과 구간만 보여 줌 ([IDENTIFY_FORMAT.md](IDENTIFY_FORMAT.md)) |
| `PhysForgeCLI modules` | 물리 모듈 목록 (소스로 실행할 때 motion 은 mujoco 를 설치해야 사용 가능) |
| `PhysForgeCLI cfx-import <파일> [-o 조건.json]` | CFX 설정(.out .ccl .def .res)을 조건 파일로 (`.def`·`.res` 는 CFX 의 cfx5cmds 사용) |
| `PhysForgeCLI cfx-results <파일.res> [-o 폴더] [--cells 400,280]` | CFX 결과를 PhysForge 결과(JSON·CSV)로 (CFX 의 cfx5export 사용) |
| `PhysForgeCLI cfx-export <조건.json> [-o 파일.ccl]` | 조건을 CFX-Pre 에서 불러올 CCL 로 |

종료 코드: `0` 수렴, `1` 미수렴(최대 반복 도달·발산), `2` 입력 오류. 역계산은 `0` 채택(단계를 나눴으면 하나라도), `1` 끝나지 않음, `2` 입력 오류, `3` 채택 안 함.

## 예

```
PhysForgeCLI new cavity -o cavity.json
PhysForgeCLI run cavity.json -o results --every 100
```
출력: 잔차가 100회마다 찍히고, 끝나면 `results\cavity_re100.result.json`, `.cells.csv`, `.walls.csv`,
`.residuals.csv`, `.case.json`이 생깁니다.

## 배치 파일 (여러 조건)

```json
{
  "format": "physforge.batch",
  "format_version": "1.0",
  "base_case": "cavity.json",
  "sweep": { "boundaries.ymax.velocity[0]": [0.5, 1.0, 2.0] },
  "cases": [
    { "name": "cavity_Re400", "set": { "material.viscosity": 0.0025, "mesh.cells": [64, 64] } }
  ],
  "case_files": ["other.json"],
  "output_dir": "batch_results",
  "jobs": 2
}
```

- `base_case`: 기준 조건 (파일 경로 또는 JSON 객체)
- `sweep`: 값들의 모든 조합을 만듭니다 (위 예: 3개)
- `cases`: 이름 붙인 변형. `set`의 경로는 점과 `[번호]`로 씁니다
- `case_files`: 그대로 계산할 조건 파일들
- 실행: `PhysForgeCLI batch sweep.json` → 조건마다 결과 파일 + `batch_summary.csv`, `batch_summary.json`
- 구조·운동 조건이 있으면 `batch_summary.csv` 의 뒤에 `max_displacement`, `max_von_mises`, `frequency_1` …, `final.<열>` 이 붙습니다

예제: `examples/cavity_sweep.batch.json`. 조건 파일의 모든 항목: [CASE_FORMAT.md](CASE_FORMAT.md).

## 다른 프로그램에서 쓰기

결과 파일 형식과 C++ 읽기 예제는 [RESULT_FORMAT.md](RESULT_FORMAT.md)에 있습니다.
여러 조건 결과(`batch_summary.csv`)를 표로 만들어 로봇 시뮬레이터의 항력 표 등으로 쓸 수 있습니다.

## CFX 연동

- CFX 가 설치된 PC 에서는 설치 폴더를 자동으로 찾습니다. 찾지 못하면 환경 변수 `PHYSFORGE_CFX_BIN` 에 `...\CFX\bin` 폴더를 적으세요.
- 가져온 설정은 재료·난류 모델·벽 처리·온도 여부·입구 속도(식 포함)·출구 압력·벽 열 조건을 옮깁니다. 단위가 붙은 값은
  SI 로 바꿉니다 (`25 [C]` → 298.15 K, `10 [mm]` → 0.01 m, `2 [bar]` → 200000 Pa). 모르는 단위가 있으면 그 값은 쓰지 않고 알려 줍니다.
- 경계 이름이 `xmin` `xmax` `ymin` … 이면 (PhysForge 가 내보낸 CCL) 그 면에 그대로 넣습니다. 다른 이름은
  상자 면으로 자동 대응한 내용(입구→왼쪽, 출구→오른쪽, 열린 경계→위, 대칭→앞뒤, 나머지 벽)이 메시지로 나오니 확인하세요.
- 결과 가져오기는 CFX 노드 값을 PhysForge 격자로 옮깁니다(가까운 노드 8개의 거리 가중 평균). 물체가 있던 곳은 노드가 없어 고체 셀로 표시됩니다.
