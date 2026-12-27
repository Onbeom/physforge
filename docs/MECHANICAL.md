# 구조 모듈 — 변위, 응력, 고유 진동수, 부착면 사이 강성

물건이 힘을 받아 얼마나 휘는지, 어디에 응력이 몰리는지, 어떤 빠르기로 떨리는지 계산합니다. **선형 탄성**(작은 변형, 변형에 비례하는 힘)
유한요소이고 요소는 10절점 사면체입니다. 조건 파일의 `physics` 는 `"mechanical"`. 모든 값은 SI. 코드: `physforge/physics/mechanical/`.

상자 모양은 바로 계산됩니다. CAD 파일과 입체를 더하고 뺀 모양은 격자 생성기 **Netgen** 이 필요합니다:
설치 파일에는 들어 있고, 소스로 실행할 때는 `pip install netgen-mesher` (LGPL-2.1, 약 37 MB).

예제: `cantilever`(외팔보), `plate_with_hole`(구멍 뚫린 판), `camera_bracket`(카메라 받침).

**안 하는 것**: 큰 변형, 소성(영구 변형), 접촉·들뜸, 피로, 방향에 따라 다른 재료(3D 프린터 적층 방향), 시간에 따른 충격.
응력이 항복 강도에 가깝거나 변위가 두께만큼 크면 이 계산의 답은 맞지 않습니다.

## 1. 조건 파일

```json
{"format": "physforge.case", "format_version": "1.0", "physics": "mechanical", "name": "bracket",
 "geometry": {"type": "file", "path": "bracket.step", "unit": "mm"},
 "mesh": {"size": 0.003, "grading": 0.3, "curvature": 2.0},
 "material": {"young": 3.0e9, "poisson": 0.35, "density": 1240.0},
 "supports": {"base": {"on": {"plane": "z", "at": "min"}, "type": "fixed"}},
 "loads": {"weight": {"type": "gravity", "vector": [0, 0, -9.81]}},
 "masses": {"camera": {"on": {"faces": [7]}, "mass": 0.07, "at": [-0.012, 0.015, 0.038]}},
 "probes": {"top": {"point": [0.0, 0.015, 0.05]}},
 "damping": {"ratio": 0.02},
 "analysis": {"static": true, "modes": 4, "response": {"type": "base", "axis": "x", "from": 5, "to": 300, "points": 200}},
 "output": {"formats": ["json", "csv", "vtu"]}}
```

### 형상과 격자

| `geometry.type` | 키 |
|---|---|
| `box` | `origin`, `size` [m] |
| `solids` | `solids`: `box`(`min`, `max`) · `cylinder`(`start`, `end`, `radius`) · `sphere`(`center`, `radius`), 차례로 `op` `add` 또는 `cut` |
| `file` | `path`, `unit` (`mm` `cm` `m` `in` `ft`). STEP·IGES·BREP, 또는 겉면이 **닫힌** STL·OBJ·PLY·OFF·3MF·glTF. 닿아 있는 여러 입체는 붙은 부품이 됩니다 |

`mesh`: 상자는 `cells` [x, y, z 나누는 수] 또는 `size`. 다른 모양은 `size`(가장 큰 사면체 [m], 비우면 벽 두께에 하나쯤), `grading`(크기가 변하는 빠르기 0.1 ~ 1),
`curvature`(둥근 곳을 얼마나 잘게), `refine`: `[{"box": [[…], […]], "size"}]`(상자 안을 더 잘게).

### 재료 — `material`, `parts`

`young`(탄성계수 [Pa]), `poisson`(푸아송비, 0.4999 미만), `density` [kg/m³]. 부품마다 다르면 `parts`: `{"2": {"young": …}}`(부품 번호).
3D 프린터 재료는 채움 비율과 방향에 따라 몇 배씩 다릅니다. **재서 역계산으로 찾는 것을 권합니다.**

### 자리 고르기 — `on`

받침·하중·붙은 물건이 닿는 겉면입니다. 여러 조건을 함께 적으면 모두 맞는 곳입니다.

| 쓰는 법 | 뜻 |
|---|---|
| `"xmin"` … `"zmax"` | 상자의 면 |
| `{"faces": [3, 7]}` | 면 번호. 화면의 형상 그림과 `result.json` 의 `faces` 에 나옵니다 |
| `{"plane": "z", "at": "min"}` | 그 축에 수직인 평면 (`min` · `max` · 좌표) |
| `{"cylinder": "z", "center": [a, b], "radius": r}` | 구멍이나 축의 둥근 면 |
| `{"box": [[…], […]]}` | 상자 안에 있는 부분만 |

### 받침, 하중, 붙은 물건

| `supports.<이름>.type` | 키 |
|---|---|
| `fixed` | `axes` (`"xyz"` 기본, `"x"` 처럼 일부만) |
| `displacement` | `value` `{"x": 0.0001}` 정해진 만큼 밀기 |
| `spring` | `stiffness` [x, y, z] 전체 용수철 상수 [N/m] (고무 발, 볼트 조임) |

| `loads.<이름>.type` | 키 |
|---|---|
| `force`, `moment` | `vector` [N], [N·m], `at`(힘이 작용하는 점, 없으면 면의 가운데). 면을 굳히지 않고 나눠 줍니다 |
| `pressure` | `pressure` [Pa] (안으로 누르면 +) |
| `gravity` | `vector` [m/s²]. 붙은 물건의 무게도 셉니다 |
| `flow` | `file`: 유체 3D 결과의 `.walls.csv` 또는 `.obstacles.csv`. 압력과 벽 마찰을 이 겉면에 옮깁니다. 두 격자가 달라도 **힘의 합은 유체 결과와 같습니다**. `offset`, `reference_pressure`, `sides`, `on`(받을 면) |

`masses.<이름>`: `on`, `mass` [kg], `at`(무게중심), `inertia` [kg·m²] 3개. 카메라·모터처럼 단단한 물건을 면에 답니다.

### 계산과 볼 것

| 키 | 뜻 |
|---|---|
| `analysis.static` | 변위, 응력, 받침의 힘 |
| `analysis.modes` | 구할 고유 진동수의 수. 받침이 없으면 저절로 움직이는 방향을 빼고 셉니다 |
| `analysis.response` | 일정한 빠르기로 계속 흔들 때. `type` `base`(바닥을 `axis` 로 흔듦 → 자리의 가속도 / 바닥의 가속도) 또는 `force`(하중을 흔듦 → 변위 [m]). `from`, `to` [Hz], `points` |
| `damping.ratio` | 감쇠비 (0 ~ 1). 모드마다 다르면 목록. **재지 않으면 알 수 없는 값**이고, 공진에서 흔들리는 크기를 거의 혼자 정합니다 |
| `probes.<이름>.point` | 값을 볼 자리 |
| `interfaces.<이름>` | 다른 부품이 붙는 면(`on`, `at`). 부착면끼리의 강성·질량 행렬과 유연도를 냅니다 |

`interfaces` 의 결과(`between.<이름>.stiffness`, 6×6: x y z rx ry rz)는 로봇 시뮬레이터에서 **휘는 받침을 용수철 관절로** 바꿔 넣을 때 씁니다.
부착면은 굳은 면으로 보므로 실제보다 조금 단단합니다.

## 2. 결과

| 파일 | 내용 |
|---|---|
| `이름.result.json` | 형식 `physforge.mechanical_result` 1.0. `summary`: 질량·무게중심·관성, 가장 큰 변위와 응력과 그 자리, 받침의 힘, 볼 자리의 변위, 고유 진동수, 방향마다의 유효 질량, 부착면 강성, 진동의 꼭대기. `faces`: 면마다 번호·넓이·가운데·방향 |
| `이름.nodes.csv` | 절점마다 자리, 변위, 응력 6개, von Mises |
| `이름.response.csv` | 진동수마다 자리·방향의 크기와 위상 |
| `이름.vtu` | ParaView 에서 여는 격자와 결과 (진동 모양 포함) |

**응력의 어림 오차**(`stress_error`)는 요소마다 구한 응력과 이어 붙여 고르게 한 응력의 차이입니다. 10 % 를 넘으면 알려 줍니다.
날카로운 안쪽 모서리와 고정한 끝의 응력은 격자를 잘게 할수록 **끝없이 커집니다**. 그런 곳의 값은 읽지 말고 둥글게 만든 모양으로 계산하세요.

## 3. 역계산에서 잴 수 있는 것

시간 기록이 아니라 값 하나씩(`segments[].values`)을 받습니다. 구간마다 `set` 으로 조건(추의 무게 등)을 바꿀 수 있습니다.

| `quantity` | 다른 키 | 뜻 |
|---|---|---|
| `displacement` | `target`(probes 이름) 또는 `position`, `axis` | 변위 [m] |
| `strain` | 같음, `axis` 또는 `direction` [x, y, z] | 변형률 (스트레인 게이지) |
| `reaction` | `target`(받침 이름), `axis` | 받침의 힘 [N] |
| `natural_frequency` | `mode` (1부터) | 고유 진동수 [Hz] |
| `response` | `target`/`position`, `axis`, `frequency` | 진동 응답의 크기 |

- 고유 진동수만으로는 탄성계수와 밀도의 **비**만 알 수 있습니다(`group`). 무게를 재거나, 무게를 아는 추를 달고 한 번 더 재면 나뉩니다.
- 처짐만으로는 탄성계수와 하중의 비만 압니다. 추처럼 아는 힘으로 미세요.
- 가까운 두 모드의 차례가 바뀌는 범위(예: 정사각 단면)에서는 `mode` 번호가 서로 바뀔 수 있습니다. 진동 방향을 보고 번호를 확인하세요.

## 4. 검증 (`tests/test_mechanical.py`)

| 문제 | 정답 | 허용 차이 |
|---|---|---|
| 외팔보의 처짐 (끝의 힘·모멘트·제 무게) | 보 이론 (전단 포함) | 1 % |
| 외팔보 가운데의 굽힘 응력 | M·z / I | 1 % |
| 고르게 당기기 | 정확한 답 | 1e-8 |
| 고유 진동수 (고정·공중) | 보 이론 | 1 % |
| 떨어진 자리에 단 물건의 진동수 | 보 + 점질량의 식 | 1 % |
| 부착면 사이 유연도 | 보 이론 | 1 ~ 1.5 % |
| 바닥 흔들기 | 용수철 하나 · 추 하나의 식 | 1 % |
| 용수철 받침의 처짐, 반력 | 무게 / k | 0.1 % |
| 고른 변형을 준 불규칙 격자 (패치 시험) | 정확한 답 | 1e-10 (휜 요소가 있으면 1e-4) |
| 구멍 뚫린 판의 응력 집중 | Peterson 의 곡선 | 3 % |
| 격자를 절반으로 | 에너지 오차가 5배 넘게 줄어듦 | — |
| 유체 하중의 합 | 유체 결과의 힘 | 1e-6 |

고정한 끝 바로 옆의 응력은 보 이론과 다릅니다(가로로 못 줄어들어서). 그래서 응력은 가운데에서 비교합니다.
