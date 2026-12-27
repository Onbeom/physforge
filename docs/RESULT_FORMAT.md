# PhysForge 결과 파일 형식 — `physforge.result` 1.2.0

이 문서는 `physforge/physics/cfd/export.py` 가 **실제로 쓰는** 결과 파일을 설명합니다.
외부 프로그램(예: C++ 로봇 시뮬레이터)이 PhysForge 의 유동 결과를 읽을 때 기준으로 씁니다.
키 이름·열 이름 등 식별자는 원문(영어) 그대로 적습니다.

- 형식 이름: `"physforge.result"`
- 이 문서는 **유체(cfd)** 결과입니다. 구조는 `physforge.mechanical_result` ([MECHANICAL.md](MECHANICAL.md) 2절), 운동은
  `physforge.motion_result` ([MOTION.md](MOTION.md) 2절), 역계산은 `physforge.identify_result` ([IDENTIFY_FORMAT.md](IDENTIFY_FORMAT.md))
- 형식 버전: `"1.2.0"` (`format_version`) — 1.1.0 은 1.0.0 에 온도 항목을(3.12 절), 1.2.0 은 물체 겉면 파일을(4.4 절) 더한 것입니다. 기존 항목은 그대로입니다
- 단위: **SI** 전체 (m, s, kg, Pa)
- 문자 인코딩: UTF-8 (BOM 없음), 줄바꿈 LF (`\n`, Windows 에서도 동일)

---

## 1. 파일 목록

케이스 이름이 `NAME` 일 때 (이름은 `safe_name` 으로 정리됨: 영문·숫자·한글·`. _ -` 외의 문자는 `_`):

| 파일 | 내용 | 언제 쓰이나 |
|---|---|---|
| `NAME.result.json` | 전체 결과: 메타데이터, 격자, 셀 중심 필드, 면 속도(staggered), 파생량(힘·유량·압력강하) | `formats` 에 `json` 포함 시 |
| `NAME.cells.csv` | 셀 하나당 한 줄 (x 가 가장 빠르게 변함), 맨 위 `#` 메타데이터 줄 | `formats` 에 `csv` 포함 시 |
| `NAME.walls.csv` | 벽(no-slip) 경계면 하나당 한 줄: 압력, 전단응력, y+ | `csv` |
| `NAME.residuals.csv` | 반복별 잔차 이력 | `csv` |
| `NAME.obstacles.csv` | 물체 겉면 하나당 한 줄: 압력, 전단응력 (1.2.0) | `csv`, 물체가 있을 때 |
| `NAME.case.json` | 이 결과를 만든 조건 파일 (`physforge.case`, CASE_FORMAT.md 참고) | 항상 |

CLI (`python main.py run`, `batch`) 는 기본으로 `json,csv` 를 모두 씁니다.
모든 파일은 같은 폴더에 생기며, `result.json` 의 `files` 항목에 상대 파일 이름이 들어 있습니다.

---

## 2. 좌표계와 격자

### 2.1 좌표계 (`coordinate_system`)

- 데카르트 **오른손 좌표계**: x 오른쪽, y 위쪽, (3D) z 는 보는 사람 쪽.
- 축 순서: axis 0 = x, axis 1 = y, axis 2 = z.
- **2D 결과는 z 방향 단위 깊이(1 m)당 값**입니다. 힘은 N/m, 질량유량은 kg/(s·m).
- 계산 영역은 상자(box): `domain_min = origin`, `domain_max = origin + size`.

### 2.2 격자 (`grid`)

구조 격자(structured Cartesian). 축마다 셀 개수 `nx, ny, (nz)` 와 **면(경계선) 좌표** 배열이 있습니다.

- `x_faces` : 길이 `nx + 1`, 셀 경계 x 좌표 (오름차순, 첫 값 = origin[0], 끝 값 = origin[0] + size[0])
- `x_centers`: 길이 `nx`, 셀 중심 x 좌표 = 이웃한 두 면의 중간
- y, z 도 같음 (`y_faces`, `y_centers`, `z_faces`, `z_centers`)
- 셀 크기는 균일하지 않을 수 있습니다 (grading). 항상 배열 값을 쓰고, 간격을 가정하지 마세요.
- 셀 개수: `cell_count = nx * ny (* nz)`

**인덱스 순서 — x 가 가장 빠름 (Fortran / column-major):**

```
index = i + nx*j              (2D)
index = i + nx*j + nx*ny*k    (3D)
0 <= i < nx, 0 <= j < ny, 0 <= k < nz
```

셀 `(i, j, k)` 의 중심 좌표는 `(x_centers[i], y_centers[j], z_centers[k])` 입니다.

---

## 3. `NAME.result.json`

압축 JSON (공백 없음), UTF-8 (`ensure_ascii=False`, 한글이 그대로 들어감).
숫자: 셀 필드·면 속도는 **유효숫자 9자리**, 격자 좌표는 **12자리**로 반올림됩니다.

### 3.1 최상위 키

| 키 | 타입 | 설명 |
|---|---|---|
| `format` | string | 항상 `"physforge.result"` |
| `format_version` | string | `"1.2.0"` |
| `generator` | object | `name` (`"PhysForge"`), `version` (프로그램 버전, 예 `"0.1.0"`), `module` (`"cfd"`), `method` (예 `"finite volume, staggered Cartesian grid, SIMPLEC"`) |
| `created_utc` | string | ISO 8601 UTC, 초 단위 (예 `"2026-12-23T02:05:28+00:00"`) |
| `case_name` | string | 케이스 이름 (`case.name`) |
| `units` | object | 단위 표 (3.2) |
| `coordinate_system` | object | 3.3 |
| `grid` | object | 3.4 |
| `physics` | object | 3.5 |
| `convergence` | object | 3.6 |
| `fields` | object | 셀 중심 필드 (3.7) |
| `face_velocity` | object | staggered 면 속도 (3.8). 내보내기 옵션 `include_faces=False` 이면 없음 (CLI/배치는 항상 포함) |
| `derived` | object | 파생량: 힘, 유량, 압력강하 (3.9) |
| `files` | object | 함께 쓴 파일 이름 (3.10) |
| `case` | object | 계산에 쓴 조건 전체 (`physforge.case` 구조, 3.10) |

### 3.2 `units`

```json
{"system": "SI", "length": "m", "velocity": "m/s",
 "pressure": "Pa (gauge, relative to the operating pressure; closed domains: relative to the reference cell)",
 "density": "kg/m^3", "dynamic_viscosity": "Pa*s", "k": "m^2/s^2", "omega": "1/s", "nu_t": "m^2/s",
 "vorticity": "1/s", "wall_shear_stress": "Pa",
 "force": "N (3D) or N/m per unit depth (2D)", "mass_flow": "kg/s (3D) or kg/(s*m) per unit depth (2D)"}
```

**압력은 게이지 압력(Pa)** 입니다. 출구가 있으면 출구 압력(보통 0) 기준, 출구가 없는 닫힌 영역(예: 공동 유동)이면
첫 번째 유체 셀(기준 셀)의 압력이 0 이 되도록 맞춘 상대값입니다.

### 3.3 `coordinate_system`

| 키 | 예 | 설명 |
|---|---|---|
| `type` | `"cartesian"` | |
| `handedness` | `"right"` | 오른손 좌표계 |
| `axes` | `["x","y"]` / `["x","y","z"]` | |
| `origin` | `[0.0, 0.0]` | 영역 최소 모서리 (m) |
| `description` | `"x to the right, y up; 2D results are per unit depth in z"` (3D: `"x to the right, y up, z toward the viewer"`) | |
| `domain_min` | = `origin` | |
| `domain_max` | `origin + size` | |

### 3.4 `grid`

| 키 | 타입 | 설명 |
|---|---|---|
| `type` | string | `"structured_cartesian"` |
| `dimension` | int | 2 또는 3 |
| `cells` | int[dim] | `[nx, ny(, nz)]` |
| `cell_count` | int | 전체 셀 수 |
| `origin`, `size` | float[dim] | m |
| `index_order` | string | `"x fastest: index = i + nx*j"` (3D: `" + nx*ny*k"` 추가) |
| `grading` | object[dim] | 조건 파일의 격자 분포 설정 그대로 (CASE_FORMAT.md 참고) |
| `x_faces`, `y_faces`, `z_faces` | float[n+1] | 면 좌표 (m) |
| `x_centers`, `y_centers`, `z_centers` | float[n] | 셀 중심 좌표 (m) |

### 3.5 `physics`

| 키 | 설명 |
|---|---|
| `model` | `"incompressible, steady, Newtonian"` |
| `turbulence` | `"laminar"` 또는 `"k-omega-sst"` |
| `density` | kg/m³ |
| `dynamic_viscosity` | Pa·s (분자 점성) |
| `gravity` | m/s², 길이 dim |
| `boundaries` | 각 면(`xmin`…`zmax`)의 경계조건. **기본값이 채워진(정규화된)** 형태 (예: `velocity_inlet` 에 `profile`, `turbulence_intensity`, `viscosity_ratio` 가 항상 있음) |
| `obstacles` | 장애물 목록 (조건 파일 그대로) |

### 3.6 `convergence`

| 키 | 설명 |
|---|---|
| `converged` | bool. 모든 잔차가 `tolerance` 아래로 내려갔는지 |
| `iterations` | 수행한 반복 수 |
| `tolerance` | 조건 파일의 `solver.tolerance` (없으면 `null`; 이 경우 솔버 기본값 1e-5 가 쓰임) |
| `final_residuals` | 마지막 반복의 잔차 `{이름: 값}` |
| `residual_definition` | 잔차 정의 설명 문자열 |

잔차 이름: `continuity`, `x-velocity`, `y-velocity`, (`z-velocity`), 난류일 때 `k`, `omega`.
운동량 잔차 = Σ|r| / (Σ|aP·φ| + 1e-3·U_ref·Σ aP), k·omega 잔차 = Σ|r| / Σ|aP·φ|,
continuity = Σ|질량 불균형| / max(처음 5회 반복 중 최대값, 1e-6·ρ·U_ref·V^((d−1)/d)) (V = 영역 부피, d = 차원).

### 3.7 `fields` — 셀 중심 필드

| 키 | 설명 |
|---|---|
| `location` | 항상 `"cell_center"` |
| `info` | 필드별 `{"unit": ..., "description": ...}` |
| `solid` | int[cell_count], **1 = 장애물 안의 셀**, 0 = 유체 |
| 각 필드 | float[cell_count], x-fastest 순서 |

| 필드 | 단위 | 위치/정의 | 언제 |
|---|---|---|---|
| `u`, `v`, (`w`) | m/s | 셀 중심 속도 = 양쪽 면 속도의 평균 | 항상 (`w` 는 3D) |
| `p` | Pa | 게이지 정압 | 항상 |
| `speed` | m/s | 속도 크기 √(u²+v²(+w²)) | 항상 |
| `vorticity` | 1/s | 2D: z 와도 ω_z = ∂v/∂x − ∂u/∂y (반시계 방향 회전이 +). 3D: 와도 크기 \|ω\| | 항상 |
| `k` | m²/s² | 난류 운동 에너지 | `k-omega-sst` |
| `omega` | 1/s | 비소산율 | `k-omega-sst` |
| `nu_t` | m²/s | 난류(와)동점성 μ_t/ρ | `k-omega-sst` |

**장애물 셀(`solid == 1`)**: `u, v, w, p, speed, vorticity, k, nu_t` 는 0 입니다.
`omega` 는 0 이 아니라 표시용 벽 값(60·μ / (ρ·0.075·h²), h = 맞닿은 유체 셀의 반 두께 중 최솟값, 맞닿은 유체가 없으면
그 셀의 가장 짧은 변의 절반)이 들어 있으니,
장애물 셀은 `solid` 로 걸러 쓰세요.

### 3.8 `face_velocity` — staggered 면 속도 (정확한 계산값)

솔버는 엇갈린 격자(staggered grid)를 씁니다. 속도 성분 d 는 축 d 에 수직인 면 위에 있습니다.
셀 중심 속도(3.7)는 이 값을 평균한 것이고, 질량 보존을 정확히 만족하는 값은 이 면 속도입니다.

| 키 | `shape` | 위치 |
|---|---|---|
| `x_faces_u` | `[nx+1, ny(, nz)]` | `(x_faces[i], y_centers[j], z_centers[k])` |
| `y_faces_v` | `[nx, ny+1(, nz)]` | `(x_centers[i], y_faces[j], z_centers[k])` |
| `z_faces_w` (3D) | `[nx, ny, nz+1]` | `(x_centers[i], y_centers[j], z_faces[k])` |

각 항목은 `{"shape": [s0, s1(, s2)], "values": [...]}` 이고 `values` 길이 = shape 의 곱.
순서는 **그 shape 기준으로 x-fastest**: `index = i + s0*j + s0*s1*k`.
경계면도 포함됩니다: 입구 면 = 입구 속도, 벽·대칭면의 수직 성분 = 0, 출구 면 = 계산값. 장애물에 닿은 면은 0.
`description` 키에 설명 문자열이 있습니다.

### 3.9 `derived` — 파생량

| 키 | 설명 |
|---|---|
| `summary.max_speed` | 유체 셀의 최대 셀 중심 속도 크기 (m/s) |
| `summary.pressure_min`, `summary.pressure_max` | 유체 셀 압력 최소/최대 (Pa) |
| `summary.elapsed_s` | 계산 시간 (s) |
| `pressure_drop` | (입구 면들의 평균 압력) − (출구 면들의 평균 압력), Pa. 각 면의 평균은 경계면 압력의 면적가중 평균: 압력 출구는 지정한 출구 압력, 그 밖의 면은 첫 두 셀 층에서 선형 외삽한 값. 입구와 출구가 모두 있을 때만 값, 아니면 `null` |
| `mass_flow` | 열린 면(`velocity_inlet`, `pressure_outlet`)마다 질량유량. **양수 = 영역 밖으로 나감**, 음수 = 들어옴. 3D kg/s, 2D kg/(s·m). 수렴하면 합계 ≈ 0 |
| `walls` | no-slip 면(`wall`, `moving_wall`)마다 `{force_pressure, force_viscous, force_total, mean_shear, max_yplus}` |
| `obstacles` | 장애물이 있으면 **모든 장애물을 합친** `{force_pressure, force_viscous, force_total}`, 없으면 `null` |

**힘의 부호 규약**: 모든 힘은 **유체가 벽/장애물에 가하는 힘**이며, 전역 좌표축 성분 `[Fx, Fy(, Fz)]` 입니다.

- 압력 힘 = Σ p · A · n_out. n_out 은 유체 영역에서 바깥(벽 안쪽)을 향하는 단위 법선입니다.
  예: `ymin` 벽은 n_out = (0, −1), 양의 게이지 압력은 바닥을 −y 로 누릅니다.
  장애물: 유체가 장애물 면을 미는 방향 (+x 로 흐르는 유동에서 항력 Fx > 0).
- 점성 힘 = Σ τ · A, τ = μ · (u_t,cell − u_t,wall) / (h/2) (h = 벽에 붙은 셀 두께).
  유체가 벽보다 +x 로 빠르면 벽을 +x 로 끕니다.
  벽은 분자 점성 μ 를 쓰고(벽 해상 가정), 장애물 표면도 똑같이 μ 를 씁니다.
- `force_total = force_pressure + force_viscous`.
- `mean_shear` = 그 면의 \|τ\| 단순 평균 (Pa), `max_yplus` = 최대 y+.
- 여기서 p 는 벽에 붙은 셀의 **중심** 압력입니다 (벽으로 외삽하지 않음).

### 3.10 `files`, `case`

```json
"files": {"cells_csv": "NAME.cells.csv", "walls_csv": "NAME.walls.csv",
          "residuals_csv": "NAME.residuals.csv", "obstacles_csv": "NAME.obstacles.csv", "case_json": "NAME.case.json"}
```

`obstacles_csv` 는 물체가 있을 때만 있습니다.

CSV 를 쓰지 않으면 `case_json` 만 있습니다. `case` 는 계산에 쓴 조건 객체 전체입니다
(`NAME.case.json` 은 같은 내용에 `format`/`format_version`/`physics` 가 찍힌 것).

### 3.11 알려진 제한 (1.0.0)

- 계산이 NaN 으로 발산한 결과도 내보내집니다. 이때 숫자가 아닌 값(NaN/무한대)은 JSON 에서 `null` 로
  쓰입니다(파일은 항상 표준 JSON, nlohmann::json 으로 읽힘). 배열 원소가 `null` 일 수 있으니
  `is_null()` 을 확인하세요. CSV 에서는 `nan` 문자열로 쓰입니다.
  `convergence.converged == false` 이면 결과를 신뢰하지 마세요.

---

### 3.12 1.1.0 에서 추가 (온도 계산을 켠 경우에만)

- `fields.T` — 셀 중심 온도 (K). 고체 셀(`solid = 1`)에도 값이 있습니다.
- `units.temperature` = `K`, `units.heat_flux` = `W/m^2 (positive = into the fluid)`, `units.heat_rate` = `W (3D) or W/m per unit depth (2D)`
- `derived.heat` = `{"walls": {면: {"heat_rate", "mean_heat_flux", "mean_wall_temperature"}}, "enthalpy_outflow": {열린 면: W},
  "conduction_outflow": {입구 면: W}, "temperature_min", "temperature_max", "solid_temperature_max"}` —
  `enthalpy_outflow` 는 대류로 나간 열(0 K 기준), `conduction_outflow` 는 입구의 고정 온도면을 통해 전도로 나간 열입니다.
  두 합을 더하면 유체가 실어 나간 열이고, 정상 상태에서는 벽 `heat_rate` 합(+ 고체 발열)과 같습니다.
  입구에 `temperature` 가 없으면 유입 온도는 `initial.temperature` 입니다.
- `wall_functions` (자동 벽함수를 쓴 난류 계산에서만) = `{"description", "walls": [{"wall": "box", "side": 면} 또는
  {"wall": "obstacle", "axis": 0|1|2, "where": "hi"|"lo"}, "cells": [셀 번호 (x 가 가장 빠름)], "mu_w": [Pa s]]}` —
  벽 첫 셀의 유효 벽 점성. 벽 마찰 = μ_w × (벽과의 속도 차) / (첫 셀 높이 / 2). 파일을 다시 열 때 이 값으로 벽 힘을 다시 계산합니다
  (이 항목이 없는 파일은 저장된 속도로 벽함수를 다시 계산).
- `NAME.cells.csv`: `T` 열 (필드 열 뒤, `solid` 앞)
- `NAME.walls.csv`: 마지막에 `T_wall` (K), `q_wall` (W/m², + 는 유체로) 열
- 열 위치는 경우마다 다를 수 있으니(난류·온도 여부) CSV 는 항상 **헤더 이름으로** 열을 찾으세요.

---

## 4. CSV 파일 공통 규칙

- 맨 위에 `#` 으로 시작하는 메타데이터 줄 11개, 그다음 **헤더 한 줄**, 그다음 데이터.
- 구분자 `,`, 따옴표 없음, 실수는 `%.9g` (잔차는 `%.6e`), 정수 열(`ix, iy, iz, solid`)은 `%d`.
- 메타데이터 줄 (순서 고정, `# key=value`):

```
# format=physforge.result.cells          (walls.csv: ...walls, residuals.csv: ...residuals)
# format_version=1.2.0
# generator=PhysForge 0.1.0
# created_utc=2026-12-23T02:05:28+00:00
# case_name=square_block_water
# units=SI; coordinates m; velocity m/s; pressure Pa (gauge); shear Pa; k m^2/s^2; omega 1/s; nu_t m^2/s
# coordinate_system=cartesian right-handed; x right, y up; 2D per unit depth   (3D: ...; z toward viewer)
# origin=0,0
# size=0.5,0.1
# grid=structured_cartesian; dimension=2; cells=150,40
# order=x fastest (index = i + nx*j)                                            (3D: ... + nx*ny*k)
```

### 4.1 `NAME.cells.csv`

셀 하나당 한 줄, 총 `cell_count` 줄, x-fastest 순서 (n 번째 데이터 줄 = index n).

| 열 순서 | 2D | 3D |
|---|---|---|
| 셀 인덱스 | `ix, iy` | `ix, iy, iz` |
| 셀 중심 좌표 (m) | `x, y` | `x, y, z` |
| 속도 (m/s) | `u, v` | `u, v, w` |
| 나머지 | `p, speed, vorticity` | `p, speed, vorticity` |
| 난류일 때 | `k, omega, nu_t` | `k, omega, nu_t` |
| 마지막 | `solid` | `solid` |

예 (2D 층류): `ix,iy,x,y,u,v,p,speed,vorticity,solid`

예 (3D 난류): `ix,iy,iz,x,y,z,u,v,w,p,speed,vorticity,k,omega,nu_t,solid` — 인덱스 열 이름이 `ix/iy/iz` 라서 난류 `k` 와 겹치지 않습니다.


### 4.2 `NAME.walls.csv`

no-slip 면(`wall`, `moving_wall`)의 경계면 하나당 한 줄.
면 순서 `xmin, xmax, ymin, ymax, zmin, zmax` (해당 면만), 각 면 안에서는 x-fastest.
장애물 셀에 닿은 경계면은 빠집니다.

| 열 | 설명 |
|---|---|
| `side` | 면 이름 (문자열, 예 `ymin`) |
| `x, y(, z)` | 면 중심 좌표 (m). 벽에 수직인 좌표는 벽 위치 |
| `area` | 면 넓이 (3D m², 2D m per unit depth) |
| `nx, ny(, nz)` | **바깥 방향 단위 법선 성분** (셀 개수가 아님!) |
| `pressure` | 벽에 붙은 셀 중심의 게이지 압력 (Pa) |
| `tau_x, tau_y(, tau_z)` | 유체가 벽에 가하는 벽 전단응력 (Pa). 벽에 수직인 성분은 0 |
| `yplus` | 첫 셀 중심의 y+ = u_τ · (h/2) · ρ/μ, u_τ = √(\|τ\|/ρ) |

예 (2D): `side,x,y,area,nx,ny,pressure,tau_x,tau_y,yplus`

### 4.3 `NAME.residuals.csv`

반복 하나당 한 줄: `iteration,continuity,x-velocity,y-velocity(,z-velocity)(,k,omega)`.
`iteration` 은 1 부터.

### 4.4 `NAME.obstacles.csv` (1.2.0 에서 추가, 물체가 있을 때만)

유체 셀과 물체 셀 사이의 면 하나당 한 줄. 열: `x, y(, z), area, nx, ny(, nz), pressure, tau_x, tau_y(, tau_z)`.
뜻은 `walls.csv` 와 같습니다: 법선은 유체에서 물체 쪽, `tau` 는 유체가 물체에 가하는 전단응력.
`Σ (pressure · n + tau) · area` 가 `derived.obstacles.force_total` 입니다. 물체는 계단 모양의 셀이므로 비스듬한 면의 넓이는 실제보다 큽니다.
구조 모듈의 하중 `{"type": "flow", "file": …}` 가 이 파일을 읽습니다 (3D 만).

---

## 5. 버전 정책

`format_version` 은 `MAJOR.MINOR.PATCH`:

- **MAJOR**: 호환되지 않는 변경 — 키/열 삭제·이름 변경, 의미·단위·순서 변경.
- **MINOR**: 추가만 — 새 키, 새 필드, 새 CSV 열(기존 열 뒤에), 새 파일.
- **PATCH**: 형식은 그대로, 값 계산 수정·설명 수정.

읽는 쪽 규칙:

1. `format == "physforge.result"` 인지 확인.
2. **MAJOR 가 아는 값(1)인지 반드시 확인**하고, 다르면 읽기를 거부.
3. 모르는 키·필드는 무시 (MINOR 증가 대응). CSV 는 열 위치가 아니라 헤더 이름으로 찾기 (4.1 주의 참고).

---

## 6. C++17 예제

### 6.1 `result.json` 읽기 (nlohmann::json)

```cpp
#include <nlohmann/json.hpp>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

using json = nlohmann::json;

struct CfdResult {
    int dim = 0;
    int nx = 0, ny = 0, nz = 1;
    std::vector<double> xc, yc, zc;   // cell centres  [m]
    std::vector<double> xf, yf, zf;   // cell faces    [m]
    std::vector<double> u, v, w, p;   // cell-centre fields, x fastest
    std::vector<int> solid;           // 1 = obstacle cell

    std::size_t index(int i, int j, int k = 0) const {
        return static_cast<std::size_t>(i) + static_cast<std::size_t>(nx) * (j + static_cast<std::size_t>(ny) * k);
    }
};

CfdResult load_result(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    const json doc = json::parse(in);

    if (doc.at("format").get<std::string>() != "physforge.result")
        throw std::runtime_error("not a physforge.result file");
    const auto ver = doc.at("format_version").get<std::string>();
    if (ver.substr(0, ver.find('.')) != "1")
        throw std::runtime_error("unsupported major format version " + ver);

    CfdResult r;
    const json& g = doc.at("grid");
    r.dim = g.at("dimension").get<int>();
    const auto cells = g.at("cells").get<std::vector<int>>();
    r.nx = cells.at(0);
    r.ny = cells.at(1);
    r.nz = (r.dim == 3) ? cells.at(2) : 1;
    r.xc = g.at("x_centers").get<std::vector<double>>();
    r.yc = g.at("y_centers").get<std::vector<double>>();
    r.xf = g.at("x_faces").get<std::vector<double>>();
    r.yf = g.at("y_faces").get<std::vector<double>>();
    if (r.dim == 3) {
        r.zc = g.at("z_centers").get<std::vector<double>>();
        r.zf = g.at("z_faces").get<std::vector<double>>();
    }

    const json& f = doc.at("fields");
    r.u = f.at("u").get<std::vector<double>>();
    r.v = f.at("v").get<std::vector<double>>();
    if (r.dim == 3) r.w = f.at("w").get<std::vector<double>>();
    r.p = f.at("p").get<std::vector<double>>();
    r.solid = f.at("solid").get<std::vector<int>>();

    if (r.u.size() != g.at("cell_count").get<std::size_t>())
        throw std::runtime_error("field length does not match cell_count");
    return r;
}
```

### 6.2 `cells.csv` 읽기 (`#` 줄 건너뛰기)

```cpp
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

struct CsvTable {
    std::unordered_map<std::string, std::string> meta;  // "# key=value" lines
    std::vector<std::string> columns;                   // header row
    std::vector<std::vector<double>> rows;              // numeric data

    // first column with this name (see the note on the duplicate "k" column in 3D turbulent files)
    int column(const std::string& name) const {
        for (std::size_t c = 0; c < columns.size(); ++c)
            if (columns[c] == name) return static_cast<int>(c);
        throw std::runtime_error("no column " + name);
    }
};

// For cells.csv and residuals.csv (all columns numeric).
// walls.csv has a text first column ("side"): read that one as a string instead of std::stod.
CsvTable read_physforge_csv(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    CsvTable t;
    std::string line;
    bool have_header = false;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (line[0] == '#') {                          // metadata
            const auto eq = line.find('=');
            if (eq != std::string::npos) {
                std::string key = line.substr(1, eq - 1);
                key.erase(0, key.find_first_not_of(' '));
                t.meta[key] = line.substr(eq + 1);
            }
            continue;
        }
        std::stringstream ss(line);
        std::string cell;
        if (!have_header) {
            while (std::getline(ss, cell, ',')) t.columns.push_back(cell);
            have_header = true;
            continue;
        }
        std::vector<double> row;
        row.reserve(t.columns.size());
        while (std::getline(ss, cell, ',')) row.push_back(std::stod(cell));
        t.rows.push_back(std::move(row));
    }
    const auto& v = t.meta.at("format_version");
    if (v.substr(0, v.find('.')) != "1") throw std::runtime_error("unsupported format_version " + v);
    return t;
}

// usage:
//   CsvTable cells = read_physforge_csv("cavity_re100.cells.csv");
//   int cu = cells.column("u");
//   double u_of_row_n = cells.rows[n][cu];   // row n == cell index n (x fastest)
```

### 6.3 임의의 점 (x, y) 에서 속도 보간 (bilinear, 경계에서 clamp)

셀 중심 값과 `x_centers` / `y_centers` 를 씁니다. 점이 첫/마지막 셀 중심 바깥(벽까지 반 셀 구간이나 영역 밖)이면
가장 가까운 셀 중심 값으로 고정(clamp)합니다. 벽 위의 정확한 값(예: no-slip 0)이 필요하면 경계조건이나
`face_velocity` 를 쓰세요. 장애물 셀은 속도가 0 이므로 장애물 근처에서는 0 과 섞입니다.
3D 는 같은 방법을 z 에도 적용한 trilinear 보간입니다.

```cpp
#include <algorithm>
#include <array>
#include <vector>

// Find i0 and weight t so that q ~ (1-t)*c[i0] + t*c[i0+1]; clamps outside [c.front(), c.back()].
static void bracket(const std::vector<double>& c, double q, int& i0, double& t) {
    const int n = static_cast<int>(c.size());
    if (n < 2 || q <= c.front()) { i0 = 0; t = 0.0; return; }
    if (q >= c.back())           { i0 = n - 2; t = 1.0; return; }
    const auto it = std::upper_bound(c.begin(), c.end(), q);  // first centre > q
    i0 = static_cast<int>(it - c.begin()) - 1;
    t = (q - c[i0]) / (c[i0 + 1] - c[i0]);
}

// 2D velocity (u, v) at (x, y); for a 3D result pass the k layer (or extend to trilinear).
std::array<double, 2> velocity_at(const CfdResult& r, double x, double y, int k = 0) {
    int i0, j0;
    double tx, ty;
    bracket(r.xc, x, i0, tx);
    bracket(r.yc, y, j0, ty);
    const int i1 = std::min(i0 + 1, r.nx - 1);
    const int j1 = std::min(j0 + 1, r.ny - 1);
    auto lerp2 = [&](const std::vector<double>& f) {
        const double f00 = f[r.index(i0, j0, k)], f10 = f[r.index(i1, j0, k)];
        const double f01 = f[r.index(i0, j1, k)], f11 = f[r.index(i1, j1, k)];
        return (1 - tx) * (1 - ty) * f00 + tx * (1 - ty) * f10
             + (1 - tx) * ty * f01 + tx * ty * f11;
    };
    return {lerp2(r.u), lerp2(r.v)};
}
```
