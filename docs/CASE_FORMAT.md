# PhysForge 조건 파일 형식 — `physforge.case` 1.0

조건 파일(case) 하나는 계산 하나의 모든 설정을 담은 JSON 문서입니다.
GUI 의 "저장", CLI 의 `new`, 결과 폴더의 `NAME.case.json` 이 모두 이 형식입니다.
**모든 값은 SI 단위**입니다 (m, s, kg, Pa). 키 이름은 영어 원문 그대로 적습니다.

관련 코드: `physforge/core/case.py` (읽기/쓰기), `physforge/physics/cfd/module.py` (`_base`, 템플릿, 검사),
`physforge/physics/cfd/boundary.py` (경계조건 기본값), `physforge/physics/cfd/solver.py` (솔버 기본값),
`physforge/physics/cfd/grid.py` (격자 분포).

---

## 1. 전체 구조 (예: 템플릿 `channel`)

```json
{
  "format": "physforge.case",
  "format_version": "1.0",
  "physics": "cfd",
  "name": "channel_air",
  "description": "두 평판 사이로 공기가 흐릅니다.",
  "geometry": {"type": "box", "dimension": 2, "origin": [0.0, 0.0], "size": [0.2, 0.02], "obstacles": []},
  "mesh": {"cells": [80, 20], "grading": [{"type": "uniform"}, {"type": "uniform"}]},
  "material": {"name": "air", "density": 1.225, "viscosity": 1.7894e-05},
  "model": {"flow": "incompressible", "time": "steady", "turbulence": "laminar", "gravity": [0.0, 0.0]},
  "boundaries": {
    "xmin": {"type": "velocity_inlet", "speed": 0.1, "profile": "uniform"},
    "xmax": {"type": "pressure_outlet", "pressure": 0.0},
    "ymin": {"type": "wall"},
    "ymax": {"type": "wall"}
  },
  "initial": {"velocity": [0.0, 0.0], "pressure": 0.0},
  "solver": {"algorithm": "SIMPLEC", "scheme": "second_order_upwind", "max_iterations": 2000,
             "tolerance": 1e-05, "relaxation": {"pressure": 1.0, "momentum": 0.9, "turbulence": 0.8},
             "linear_solver": "auto"},
  "output": {"formats": ["json", "csv"]}
}
```

2D/3D 는 `geometry.size` 의 길이(2 또는 3)로 정해집니다. 3D 면 모든 벡터가 3개 값이고 `zmin`/`zmax` 경계가 추가됩니다.

---

## 2. 최상위 키

| 키 | 기본값 | 설명 |
|---|---|---|
| `format` | `"physforge.case"` | 다른 값이면 읽기 오류. 없으면 조건 파일로 간주 |
| `format_version` | `"1.0"` | MAJOR(앞자리)가 `1` 이 아니면 읽기 오류. 저장할 때 항상 `"1.0"` 으로 다시 찍힘 |
| `physics` | `"cfd"` | 물리 모듈: `cfd`, `mechanical`([MECHANICAL.md](MECHANICAL.md)), `motion`([MOTION.md](MOTION.md)). 이 문서의 3절부터는 `cfd` 입니다 |
| `name` | — | 케이스 이름. 결과 파일 이름에 쓰임 (영문·숫자·한글·`. _ -` 외 문자는 `_` 로 바뀜) |
| `description` | — | 자유 설명 |

읽을 때(`load_case`) JSON 문법 오류, 최상위가 객체가 아님, `format` 불일치, MAJOR 불일치는 `CaseError` 입니다.

---

## 3. `geometry` — 계산 영역 (형상 단계)

| 키 | 단위 | 기본값 | 설명 |
|---|---|---|---|
| `type` | — | `"box"` | 정보용 (현재 상자 영역만 지원) |
| `dimension` | — | — | 정보용. 실제 차원은 `size` 길이 |
| `origin` | m | 0 벡터 | 영역의 최소 모서리 좌표 |
| `size` | m | (필수) | `[Lx, Ly(, Lz)]`, 모두 > 0 |
| `obstacles` | — | `[]` | 상자 장애물 목록 |

### 장애물 (`obstacles[]`)

```json
{"type": "box", "name": "block", "min": [0.1, 0.04], "max": [0.12, 0.06]}
```

- `min`, `max`: 절대 좌표 (m), 길이 dim, 모든 축에서 `min < max`.
- **셀 중심이 `[min, max]` 안(경계 포함)에 있는 셀**이 고체(solid)가 됩니다. 장애물은 격자 셀 단위로 표현되므로
  장애물 크기는 셀 크기에 맞추는 것이 좋습니다.
- 영역 밖으로 나가면 경고, 안쪽 부분만 쓰입니다. 영역 전체를 막으면 계산 시작 시 오류입니다.
- 장애물 표면은 no-slip 벽으로 처리됩니다. 결과의 `derived.obstacles` 는 모든 장애물에 걸린 힘의 합입니다.

---

## 4. `mesh` — 격자 (격자 단계)

| 키 | 기본값 | 설명 |
|---|---|---|
| `cells` | (필수) | 축별 셀 수 `[nx, ny(, nz)]`. x, y 는 2 이상, z 는 1 이상 |
| `grading` | 모든 축 `uniform` | 축별 셀 크기 분포. 있으면 **축마다 한 개씩** |

셀 수 경고 기준: 2D 120,000개, 3D 60,000개 초과.

### 격자 분포 (`grading[a]`)

| `type` | 추가 키 | 의미 |
|---|---|---|
| `uniform` | — | 같은 크기 |
| `one_sided` | `ratio` = r | 기하급수 분포, **마지막 셀 / 첫 셀 = r**. r > 1 이면 최소 쪽(min)이 촘촘, r < 1 이면 최대 쪽(max)이 촘촘 |
| `two_sided` | `ratio` = r | **가운데 셀 / 양 끝 셀 = r**. r > 1 이면 양쪽 끝(예: 위아래 벽)이 촘촘 |
| `wall_refined` | `first_cell` (m), `side` = `"min"` \| `"max"` \| `"both"` (기본 `"both"`) | 벽에 붙은 첫 셀 높이를 직접 지정. 내부적으로 `one_sided`(min/max) 또는 `two_sided`(both) 비율을 계산. `first_cell × 셀 수 ≥ 길이` 이면 `uniform`. 셀 수가 적어 높이를 맞출 수 없으면 경고 |

예 (길이 1, 6칸): `one_sided ratio 4` → 면 0, 0.075, 0.173, 0.303, 0.475, 0.701, 1;
`wall_refined first_cell 0.05 side both` → 0, 0.05, 0.177, 0.5, 0.823, 0.95, 1.

난류(k-ω SST)는 벽 해상 방식이므로 벽 첫 셀 중심의 y+ ≈ 1 이 되도록 `wall_refined` 를 쓰세요
(검사에서 예상 y+ > 5 이면 경고).

---

## 5. `material` — 유체 물성 (조건 설정 단계)

| 키 | 단위 | 설명 |
|---|---|---|
| `name` | — | 정보용: `"air"`, `"water"`, `"custom"` |
| `density` | kg/m³ | ρ > 0 |
| `viscosity` | Pa·s | **동적(dynamic) 점성** μ > 0 (동점성 ν = μ/ρ 가 아님) |

프리셋: `air` ρ = 1.225, μ = 1.7894e-5 / `water` ρ = 998.2, μ = 0.0010016.

---

## 6. `model` — 물리 모델 (조건 설정 단계)

| 키 | 기본값 | 설명 |
|---|---|---|
| `flow` | `"incompressible"` | 정보용 (비압축성만 지원) |
| `time` | `"steady"` | 정보용 (정상 상태만 지원) |
| `turbulence` | `"laminar"` | `"laminar"` 또는 `"k-omega-sst"` |
| `gravity` | 0 벡터 | m/s², 체적력 ρ·g 로 운동량식에 더해짐 |

입구가 있고 층류인데 레이놀즈 수(입구 높이 또는 수력직경 기준)가 2300 을 넘으면 경고가 나옵니다.

---

## 7. `boundaries` — 경계조건 (조건 설정 단계)

상자의 각 면 `xmin, xmax, ymin, ymax` (3D 는 `zmin, zmax` 추가)에 조건을 하나씩 줍니다.
검사(validate)는 **모든 면이 지정되어야** 통과합니다 (솔버만 직접 쓰면 빠진 면은 `wall`).

| `type` | 추가 키 (기본값) | 의미 |
|---|---|---|
| `velocity_inlet` | `speed` (1.0 m/s), `profile` (`"uniform"`), `turbulence_intensity` (0.05), `viscosity_ratio` (10) | 영역 **안쪽으로** 들어오는 속도. `speed` = 입구 평균 속도. 접선 속도 0 |
| `pressure_outlet` | `pressure` (0.0 Pa, 게이지), `turbulence_intensity` (0.05), `viscosity_ratio` (10) | 정압 고정. 접선 속도는 기울기 0, 역류는 접선 속도 0 과 위 난류 값으로 들어옴 |
| `wall` | — | 정지 벽, no-slip |
| `moving_wall` | `velocity` (0 벡터, m/s) | 움직이는 벽 (예: 공동 유동의 뚜껑). 벽에 수직인 성분은 자동으로 0 |
| `symmetry` | — | 대칭면: 수직 속도 0, 접선 방향 미끄럼(전단 0) |

### 입구 속도 분포 (`profile`)

| 값 | 모양 (w = 벽에서 떨어진 정도 0~1) |
|---|---|
| `uniform` | 일정 |
| `parabolic` | 1.5·(2w − w²) — 층류 완전발달 (평행평판/덕트) |
| `power_1_7` | (8/7)·w^(1/7) — 난류 1/7 승 법칙 |

- 분포는 입구 면을 따라 **no-slip 벽(wall, moving_wall)에 닿는 방향**으로만 만들어집니다.
  양쪽이 벽이면 대칭 분포, 한쪽만 벽이면(다른 쪽 대칭면 → 반 채널) 한쪽 분포입니다.
  3D 덕트에서는 두 방향 분포의 곱입니다.
- 셀 중심에서 찍은 분포를 실제 셀 면적으로 다시 맞추므로, 유량은 격자와 관계없이 정확히 `speed × 열린 입구 넓이` 입니다.
- 장애물이 입구 일부를 막으면 `speed` 는 **열린 부분의 평균 속도**입니다. 분포의 모양은 입구 면 전체 기준 그대로입니다.

### 입구 난류 값

k = 1.5·(U·I)², ω = ρ·k / (μ·r) — U = `speed`, I = `turbulence_intensity`, r = `viscosity_ratio`.

### 검사 규칙

- `velocity_inlet` 이 있으면 `pressure_outlet` 이 최소 하나 필요 (오류).
- `speed` ≤ 0 경고, 숫자가 아니거나 유한하지 않으면 오류.
- 입구가 장애물로 완전히 막혔거나, 입구에서 출구까지 이어지는 길이 없으면 오류.
- 모든 숫자는 유한해야 하고(NaN·무한대 불가), 셀 수와 최대 반복 횟수는 정수여야 합니다.
- 유동을 일으키는 조건(입구, 움직이는 벽, 출구, 중력)이 하나도 없으면 경고.

---

## 8. `initial` — 초기값 (조건 설정 단계)

| 키 | 단위 | 기본값 |
|---|---|---|
| `velocity` | m/s | 0 벡터 |
| `pressure` | Pa | 0 |
| `k` | m²/s² | 첫 입구의 난류 값 (입구가 없으면 기준 속도로 계산) |
| `omega` | 1/s | 같음 |

정상 상태 해에는 영향이 없고 수렴 속도에만 영향을 줍니다. 난류 채널은 입구 속도로 초기화하면 빠릅니다.

---

## 9. `solver` — 솔버 설정 (계산 단계)

| 키 | 기본값 (솔버) | 템플릿 값 | 설명 |
|---|---|---|---|
| `algorithm` | `"SIMPLE"` | `"SIMPLEC"` | `"SIMPLE"` 또는 `"SIMPLEC"` (대소문자 무관) |
| `scheme` | `"second_order_upwind"` | 같음 | 운동량 대류항: `upwind`, `hybrid`, `power_law`, `second_order_upwind`, `central` |
| `turbulence_scheme` | `"upwind"` | — | k, ω 의 대류항 기법 (위와 같은 이름) |
| `max_iterations` | 2000 | 2000 (난류 3000) | 최대 반복 수 (≥ 1) |
| `tolerance` | 1e-5 | 1e-5 | 모든 잔차가 이 값보다 작으면 수렴 (6번째 반복부터 판정) |
| `relaxation.pressure` | SIMPLE 0.3 / SIMPLEC 1.0 | 1.0 | 압력 완화계수, (0, 1] |
| `relaxation.momentum` | SIMPLE 0.7 / SIMPLEC 0.9 | 0.9 | 운동량 완화계수, (0, 1] |
| `relaxation.turbulence` | 0.8 | 0.8 | k, ω 완화계수, (0, 1] |
| `linear_solver` | `"auto"` | `"auto"` | `"auto"`: 압력식은 셀 수가 2D 90,000 / 3D 25,000 이하면 직접해법, 그 외 BiCGSTAB. `"direct"`: 항상 직접해법. 다른 값(예 `"iterative"`): 항상 BiCGSTAB |

- `relaxation` 에 없는 키는 알고리즘별 기본값을 씁니다. **`algorithm` 을 SIMPLE 로 바꾸면 relaxation 도 0.3/0.7 로 바꾸세요**
  (템플릿의 1.0/0.9 는 SIMPLEC 용).
- 발산 판정: 잔차나 속도가 유한하지 않거나, 속도가 기준 속도의 10⁴ 배 + 10³ m/s 를 넘으면 중단.
- 잔차 정의: RESULT_FORMAT.md 3.6.

## 10. `output`

| 키 | 기본값 | 설명 |
|---|---|---|
| `formats` | `["json", "csv"]` | 내보낼 형식. CLI·배치는 이 값 대신 `--formats` 옵션을 씁니다 |

---

## 11. 배치 파일 — `physforge.batch` 1.0

여러 조건을 한 번에 계산합니다. 세 가지 방법을 섞어 쓸 수 있습니다.

| 키 | 설명 |
|---|---|
| `format` | `"physforge.batch"` (CLI 는 이 값으로 배치 파일인지 판단) |
| `format_version` | `"1.0"` |
| `base_case` | 기준 조건: 배치 파일 기준 **상대 경로** 또는 조건 객체(inline) |
| `cases` | 변형 목록: `[{"name": 이름, "set": {경로: 값, ...}, "case": {부분 조건}}]`. `case` 는 기준 조건에 깊게 병합, 그다음 `set` 적용. `name` 이 없으면 `<기준이름>_<순번>` |
| `sweep` | `{경로: [값, ...], ...}` — **모든 조합**(데카르트 곱)을 계산 |
| `case_files` | 따로 있는 조건 파일 경로 목록 (배치 파일 기준 상대 경로) |
| `output_dir` | 결과 폴더 (배치 파일 기준 상대 경로). CLI `-o` 가 우선, 둘 다 없으면 현재 폴더의 `batch_results` |
| `jobs` | 동시에 계산할 프로세스 수 (기본 1). CLI `-j` 가 우선 |

- 순서: `case_files` → `cases` → `sweep`. 아무것도 없고 `base_case` 만 있으면 기준 조건 하나를 계산.
- `cases`/`sweep` 은 `base_case` 가 필요합니다.
- **경로 문법**: 점으로 키를 잇고 리스트는 `[번호]` — `material.viscosity`, `boundaries.ymax.velocity[0]`, `mesh.cells[0]`.
  없는 키/자리는 새로 만들어집니다.
- sweep 이름: `<기준이름>_<경로 마지막 토큰>=<값>_...` 에서 허용되지 않는 문자(`=`, `[`, 공백 등)를 `_` 로 바꾼 것.
  저장될 파일 이름이 겹치면(공백·기호·대소문자만 다른 경우 포함) `_2`, `_3` 이 붙습니다.

### 예제

`cavity.json` 옆에 `batch.json`:

```json
{
  "format": "physforge.batch",
  "format_version": "1.0",
  "base_case": "cavity.json",
  "cases": [
    {"name": "Re400", "set": {"material.viscosity": 0.0025, "mesh.cells": [96, 96]}}
  ],
  "sweep": {
    "boundaries.ymax.velocity[0]": [0.5, 1.0, 2.0],
    "mesh.cells": [[32, 32], [64, 64]]
  },
  "output_dir": "batch_results",
  "jobs": 2
}
```

만들어지는 조건 7개 (기준 이름 `cavity_re100`):

```
Re400
cavity_re100_velocity0_0.5_cells_32_32
cavity_re100_velocity0_0.5_cells_64_64
cavity_re100_velocity0_1_cells_32_32
cavity_re100_velocity0_1_cells_64_64
cavity_re100_velocity0_2_cells_32_32
cavity_re100_velocity0_2_cells_64_64
```

결과 폴더에는 조건마다 `NAME.result.json` 등 (RESULT_FORMAT.md) 과 함께
`batch_summary.json` (`"format": "physforge.batch_summary"`, 조건별 기록 `runs`) 과
`batch_summary.csv` (열: `name,status,iterations,elapsed_s,max_speed,pressure_drop,message`) 가 생깁니다.
`status`: `converged`, `not_converged`, `diverged`, `stopped`, `failed` (검사 오류나 예외; `message` 에 이유).

---

## 13. 0.2.0 에서 추가된 키

### 13.1 `geometry.obstacles[]` — 물체(형상)
위에서부터 차례로 적용됩니다. 모든 형상 공통:

| 키 | 기본 | 설명 |
|---|---|---|
| `type` | `box` | `box`, `cylinder`, `sphere`, `naca`, `polygon`, `file` |
| `name` | | 표시 이름 |
| `mode` | `solid` | `solid` (고체를 더함) 또는 `hole` (앞의 고체를 파냄) |
| `transform` | 없음 | `{"translate": [x, y(, z)], "rotate": 각도(2D) 또는 [rx, ry, rz] (°, x→y→z 축 순서), "scale": 배율}` — 배율 → 회전(원점 기준) → 이동 순서 |
| `thermal` | 없음 | 온도 계산 시 `{"conductivity": W/(m K) (기본 237, 알루미늄), "heat_power": W (2D 는 W/m), "temperature": K (고정, 선택)}` |

| `type` | 키 |
|---|---|
| `box` | `min`, `max` (m) |
| `cylinder` | `center`, `radius`; 3D 는 `axis` (`x`/`y`/`z`), `length` (없으면 무한) — 2D 에서는 원 |
| `sphere` | `center`, `radius` — 2D 에서는 원 |
| `naca` | `code` (4자리, 예 `"0012"`), `chord` (m), `position` (앞전 좌표), `angle` (받음각 °, + 는 앞전이 위로), 3D 는 `span` [z0, z1] |
| `polygon` | `points` [[x, y], …] 또는 `loops` (여러 윤곽, 짝홀 규칙), 3D 는 `z` [z0, z1] (밀어내기) |
| `file` | `path` (조건 파일 기준 상대 경로 가능), `unit` (`mm` 기본, `cm`, `m`, `in`, `ft`), 2D 에서 3D 모델은 `section_z` (m, 자를 높이), 3D 에서 2D 도면은 `z` [z0, z1] |

`file` 형식: STEP/STP, IGES/IGS, BREP (OpenCASCADE 필요), STL, OBJ, 3MF, PLY, OFF, glTF/GLB, DXF, DWG (ODA File Converter 가 있을 때), 좌표 `.dat/.csv/.txt`.
셀 중심이 형상 안에 있으면 고체 셀입니다 (계단 모양 근사).

### 13.2 `mesh.grading[]` 의 `focus`
`{"type": "focus", "start": a, "end": b, "growth": g}` — 그 방향 셀 수는 그대로 두고 [a, b] (m) 안을 균일하게 촘촘히,
바깥은 비율 g (1~2, 기본 1.1) 를 기준으로 셀 수를 정하고, 바깥 셀이 안쪽 셀보다 작아지지 않도록 양쪽의 실제 성장률을
각각 맞춥니다 (셀 수가 적으면 g 보다 커질 수 있음). 안쪽 셀 한 칸보다 얇은 바깥 틈은 균일 구간에 합칩니다.

### 13.3 온도 (`model.energy = true`)

| 키 | 단위 | 설명 |
|---|---|---|
| `material.specific_heat` | J/(kg K) | 비열 |
| `material.conductivity` | W/(m K) | 열전도율 |
| `material.thermal_expansion` | 1/K | 열팽창계수 (부력, `model.gravity` 와 함께) |
| `model.reference_temperature` | K | 부력 기준 온도 (기본: `initial.temperature`) |
| `initial.temperature` | K | 초기 온도 (기본 293.15) |
| `boundaries.<면>.temperature` | K | 속도 입구의 유입 온도, 압력 출구의 역류 온도 |
| `boundaries.<면>.thermal` | | 벽: `{"type": "adiabatic"}`, `{"type": "temperature", "temperature": K}`, `{"type": "heat_flux", "heat_flux": W/m² (+ 는 유체로)}`, `{"type": "convection", "h": W/(m² K), "t_inf": K}` |
| `solver.relaxation.energy` | | 온도 완화계수 (기본 1.0) |
| `solver.energy_scheme` | | 온도 대류항 기법 (기본: `solver.scheme`) |

### 13.4 난류 벽 처리
`model.wall_treatment`: `resolved` (기본, 첫 셀 y+≈1) 또는 `automatic` (자동 벽함수, y+ 1~300).

## 12. 명령줄 (CLI)

```
python main.py run CASE.json [-o OUT] [--formats json,csv] [--max-iter N] [--every N] [-q]
python main.py batch FILE [FILE ...] [-o OUT] [-j JOBS] [--formats json,csv]
python main.py validate CASE.json
python main.py new TEMPLATE [-o CASE.json] [--physics cfd]
python main.py templates
python main.py modules
```

- `run`: 검사 → 계산 → 내보내기. `-o` 가 없으면 조건 파일 옆 `results/`. `--max-iter` 는 `solver.max_iterations` 덮어쓰기,
  `--every` 잔차 출력 간격(기본 50), `-q` 출력 생략.
  종료 코드: **0 수렴, 1 미수렴·발산, 2 입력 오류**(검사 오류, 파일 오류).
- `batch`: 배치 파일과 조건 파일을 섞어 줄 수 있음. 종료 코드 0 = 모두 수렴, 1 = 하나라도 미수렴/실패.
- `validate`: 검사만. 오류가 있으면 2, 경고만 있으면 0.
- `new`: 템플릿으로 조건 파일 생성. 템플릿: `cavity`, `channel`, `step`, `block`, `duct3d`, `turbulent_channel`, `cavity3d`.
