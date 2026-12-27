# 역계산 파일 형식 — `physforge.measurement` · `physforge.identify` · `physforge.parameters` 1.0

잰 결과(실물, 시험)와 같아지도록 모형의 값을 거꾸로 찾습니다. 파일 셋을 씁니다.

```
측정 파일 (measurement.json + CSV) ─┐
                                    ├─▶ identify ─▶ parameters.json · comparison.csv
무엇을 찾을지 (identify 파일) ──────┘      ▲
                                          └─ 앞 계산: PhysForge 조건 파일 또는 바깥 계산기
```

모든 값은 **SI 단위**, 각도는 rad 이고 이어진 값(±π 에서 끊기지 않게)입니다. 코드: `physforge/core/measurement.py`,
`forward.py`, `identify.py`, `estimate.py`.

```
PhysForgeCLI identify <파일.json> -o <폴더> [-j 동시수] [--resume] [--progress text|jsonl]
PhysForgeCLI identify <파일.json> --describe        찾을 수 있는 값과 구간 목록 (JSON, 계산 안 함)
```

| 종료 코드 | 뜻 |
|---|---|
| 0 | 끝났고 **채택** (떼어 둔 기록에서도 나아짐) |
| 1 | 끝나지 않음 (멈춤, 수렴 안 함) |
| 2 | 입력 오류 |
| 3 | 끝났지만 **채택 안 함** (까닭은 `rejected_because`) |

---

## 1. `physforge.measurement` — 무엇을 쟀나

```json
{"format": "physforge.measurement", "format_version": "1.0", "name": "waffle_20261213T151215",
 "series": [
   {"file": "joints.csv", "time": "t", "columns": {
      "q.wheel_left_joint": {"quantity": "joint_position", "target": "wheel_left_joint", "unit": "rad", "sigma": 0.0015, "offset": "free"},
      "i.joint2":           {"quantity": "motor_current",  "target": "joint2", "unit": "A", "sigma": 0.003}}},
   {"file": "command.csv", "role": "input", "columns": {
      "v": {"quantity": "body_velocity_command", "axis": "x", "unit": "m/s"}}}],
 "segments": [{"name": "rot_01", "t0": 12.0, "t1": 18.5, "use": "fit"},
              {"name": "rot_02", "t0": 40.0, "t1": 47.0, "use": "holdout"}]}
```

| 키 | 뜻 |
|---|---|
| `name` | 기록 이름. 여러 파일을 함께 쓸 때 서로 달라야 합니다 |
| `series[].file`, `time` | CSV 파일(측정 파일 옆 기준)과 시각 열 이름 (기본 `t`). 첫 줄은 열 이름, 빈 칸은 "그때 값 없음" |
| `series[].role` | `"input"` 이면 모형에 준 명령. 없으면 비교할 측정값 |
| `columns.<열>.quantity`, `target`, `axis` … | 무엇을 잰 열인지. 뜻은 앞 계산이 정합니다 (5절, 바깥 계산기는 그 프로그램의 설명) |
| `columns.<열>.sigma` | 잡음 크기(표준편차). 오차를 이것으로 나눕니다. 없으면 기록의 빠른 떨림에서 어림하고 알려 줍니다 |
| `columns.<열>.offset` | `"free"`: 시작점이 뜻 없는 값(바퀴 각, 바닥 위 자리). 구간마다 평균 차이를 빼고 비교합니다 |
| `segments[].name`, `t0`, `t1` | 구간 하나 = 실험 하나. 기록끼리 이름이 겹치면 `기록/구간` 으로 부릅니다 |
| `segments[].use` | `fit` 맞추기 · `holdout` 확인용 · `candidate` 아직 안 잰 후보 실험 · `ignore` |
| `segments[].set` | 그 실험의 조건 `{경로: 값}` (내장 계산만). 예: `{"boundaries.xmin.speed": 0.5}` |
| `segments[].values` | 시간이 없는 측정: `[{"quantity", "target", "axis", "position", "value", "unit", "sigma"}]`. `sigma` 필수. 쓸 수 있는 것은 5절 |
| `segments[].description` | 후보 실험의 설명 (다음 측정 제안에 그대로 나옴) |

긴 기록은 짧은 구간으로 나눕니다. 구간마다 실측 상태에서 다시 시작해야 오차가 쌓여 값을 비트는 일이 없습니다.

**후보 실험**(`candidate`)은 "이런 움직임을 재면 무엇이 정해지는가"를 미리 계산할 때 씁니다. 명령(`input`)은 실제처럼 적고,
측정 열에는 재려는 시각만 적고 값은 비워 둡니다. `sigma` 는 있어야 합니다.

## 2. `physforge.identify` — 무엇을 무엇으로 맞출까

```json
{"format": "physforge.identify", "format_version": "1.0", "name": "wheel_values",
 "forward": {"type": "external", "command": ["build/srf_forward", "--preroll", "1.0"]},
 "measurements": ["measurements/*/measurement.json"],
 "segments": ["rot_*", "str_*"], "holdout": ["mission_7/*"],
 "columns": {"i.*": {"use": false}},
 "set": {"geom.world.friction": 0.6},
 "unknowns": [
   {"path": "joint.wheel_left_joint.damping", "min": 0.001, "max": 1.0, "also": ["joint.wheel_right_joint.damping"]},
   {"path": "body.wheel_left_link.pos_y", "min": 0.12, "max": 0.18, "prior": {"value": 0.144, "sigma": 0.001},
    "also": [{"path": "body.wheel_right_link.pos_y", "factor": -1}]},
   {"path": "sensor.i.joint2.offset", "min": -0.05, "max": 0.05}],
 "method": {"folds": 5}}
```

파일 자리는 모두 이 파일이 있는 폴더 기준입니다.

| 키 | 뜻 |
|---|---|
| `forward` | 앞 계산. `{"type": "builtin", "case": "조건.json"}` 또는 `{"type": "external", "command": [...], "timeout": 300, "cwd": "폴더", "files": ["*.urdf"]}` (4절). `cwd` 는 프로그램을 띄울 폴더이고, 빼면 이 파일이 있는 폴더입니다. `files` 는 프로그램이 따로 읽는 파일들(모형, 설정)의 무늬로, 바뀌면 `--resume` 이 옛 계산을 버리는 데만 씁니다 |
| `measurements` | 측정 파일들. `*` 를 쓸 수 있습니다 |
| `segments`, `holdout` | (선택) 쓸 구간, 확인용으로 뺄 구간의 이름 무늬 (`rot_*` 또는 `기록/rot_*`) |
| `columns` | (선택) 측정 열의 설정을 덮어씁니다: `{"무늬": {"use": false}}` 안 씀, `{"무늬": {"sigma": …}}` 잡음, `{"무늬": {"role": "input"}}` **잰 값을 모형에 그대로 넣고 비교하지 않음**. 여러 무늬가 맞으면 뒤의 것이 이깁니다 |
| `set` | (선택) 찾지 않고 이 값으로 두고 계산할 모형 값 |
| `unknowns` | 찾을 값 (아래) |
| `stages` | (선택) 단계를 나눠 풀기 (2-1절) |
| `method` | 방법 (아래). 빼면 기본값 |

**찾을 값 하나**

| 키 | 기본값 | 뜻 |
|---|---|---|
| `path` | — | 모형 값의 경로. 내장은 조건 파일의 **어떤 숫자 경로든**, 바깥 계산기는 `--describe` 가 내는 이름. 또는 `sensor.<측정 열>.offset` · `scale` · `delay`(s): 센서의 치우침 · 배율 · 시간 어긋남 |
| `initial` | 모형의 지금 값 | 처음 값 |
| `min`, `max` | 처음 값의 1/10 ~ 10배 | 찾을 범위. 처음 값이 0 이하이면 꼭 적습니다 |
| `scale` | 범위가 10배 이상이고 양수면 `log` | `linear` 또는 `log` |
| `also` | — | 함께 움직일 값: `"경로"` 또는 `{"path", "factor"}` |
| `prior` | — | 미리 아는 값 `{"value", "sigma"}`. **자로 잰 치수처럼 믿을 수 있는 값은 꼭 적으세요** (3절) |
| `precision` | 값의 20 % (범위가 0 을 품으면 범위의 10 % 와 큰 쪽) | "정해졌다"고 할 95 % 구간의 반폭 |

**방법**

| 키 | 기본값 | 뜻 |
|---|---|---|
| `global` | `"cma"` (cfd · mechanical 은 `"none"`) | 전체 찾기 (CMA-ES). 매끈하고 답 근처에서 시작하면 `none` 이 빠릅니다 |
| `evaluations` | 찾을 값 하나에 150 | 전체 찾기에서 계산할 점의 수 |
| `starts` | 3 | 서로 다른 시작점의 수 (첫 번째는 처음 값) |
| `loss_scale` | 3 | 잡음의 이 배수를 넘는 오차는 덜 셉니다 (튀는 값에 강함). `null` 이면 보통 최소제곱 |
| `local_iterations`, `step` | 30, 0.002 (mechanical 0.005, cfd 0.02) | 정밀 맞추기의 최대 횟수, 미분 걸음 (찾을 범위에 대한 비). 걸음의 1·3·9 배로 재서 서로 다르면 그만큼 덜 믿습니다. 걸음이 짧아 잘 안 보이면 더 긴 걸음(범위의 10 % 까지)도 써 봅니다. 계산이 들쭉날쭉한 모형은 3절 끝의 방법으로 따로 풉니다 |
| `folds` | 5 | 기록을 몇 묶음으로 나눠 돌아가며 떼어 둘지 |
| `misfit_limit` | 3 | 맞춘 뒤 남은 오차가 잡음의 이 배수를 넘으면 채택하지 않음 |
| `prior_limit` | 3 | 찾은 값이 미리 아는 값에서 sigma 의 이 배수를 넘게 벗어나면 채택하지 않음 |
| `apply_groups` | false | 묶음으로만 정해진 값도 넣을지 |
| `jobs`, `seed` | 최대 8, 1 | 동시에 계산할 수, 난수 씨앗 (같으면 결과가 같음) |

### 2-1. 단계를 나눠 풀기 (`stages`)

명령부터 끝까지 한 번에 맞추면, 앞부분의 차이가 뒷부분의 값으로 샙니다. 예: 회전할 때 바퀴가 명령의 0.9 배로만 도는 로봇을 한 번에 맞추면
그 10 % 가 바퀴 간격으로 가서 0.288 m 가 0.319 m 로 나옵니다. 중간을 쟀다면 거기서 끊습니다:

```json
"stages": [
  {"name": "바퀴", "unknowns": [{"path": "actuator.left.kv", "also": ["actuator.right.kv"]}],
   "columns": {"x": {"use": false}, "y": {"use": false}, "yaw": {"use": false}}},
  {"name": "몸", "unknowns": [{"path": "geom.wheel_left.radius", "also": ["geom.wheel_right.radius"]}],
   "columns": {"q.wheel_*": {"role": "input"}}}]
```

- 앞에서부터 차례로 풉니다. 채택되어 적용할 수 있는 값(`apply`)은 다음 단계에서 그 값으로 **고정**합니다. 채택되지 않은 단계의 값은 처음 값으로 두고 알려 줍니다
- 단계 안에는 이 파일의 다른 키(`unknowns` `columns` `segments` `holdout` `set` `method`)를 적을 수 있습니다. 단계 밖에 적은 것은 모든 단계에 쓰이고,
  단계에 적은 것이 그 위에 덮입니다 (`columns` `method` `set` 은 항목마다, 나머지는 통째로). 모형 값 하나는 한 단계에서만 찾습니다
- 뒤 단계의 `ci95` 에는 앞 단계 값의 불확실함이 들어가지 않습니다 (고정한 값을 정확하다고 봄)
- 단계마다 따로 확인하고 따로 채택합니다. 자세한 결과는 `<결과 폴더>/1_이름/`, `2_이름/` …, 합친 결과는 결과 폴더에 있습니다
- 센서 값(`sensor.…`)은 다음 단계로 넘어가지 않습니다. 필요하면 그 단계에도 찾을 값으로 적습니다

## 3. `physforge.parameters` — 결과와 그 값어치

```json
{"format": "physforge.parameters", "format_version": "1.0", "status": "converged", "accepted": true, "rejected_because": [],
 "error": {"unit": "측정 잡음의 배수",
           "fit": {"before": 29.3, "after": 0.95, "all_found": 0.95},
           "holdout": {"before": 25.0, "after": 0.98, "improved": 1, "of": 1, "parts": [{"name": "h", "before": 25.0, "after": 0.98}]},
           "cross_validation": {"before": 29.3, "after": 0.95, "improved": 4, "of": 4, "parts": ["…"]}},
 "columns": [{"column": "yaw", "unit": "rad", "before": 0.21, "after": 0.002}],
 "parameters": [{"path": "joint.wheel_left_joint.damping", "initial": 0.05, "value": 0.083, "unit": "N*m*s/rad",
                 "ci95": [0.078, 0.089], "verdict": "determined", "reason": "", "apply": true, "note": ""}],
 "model_jitter": null, "groups": [], "warnings": [], "next_experiments": []}
```

**받는 쪽은 `accepted` 가 true 일 때 `apply` 가 true 인 값만 넣으면 됩니다.** `also` 로 묶은 값도 `parameters` 에 한 줄씩 나옵니다
(`tied_to` 에 주인 경로). `error.*.after` 는 바로 그 값들만 넣은 모형의 오차입니다. `all_found` 는 찾은 값을 모두 넣었을 때입니다.
`accepted` 는 "적용할 값들을 믿을 수 있다"는 뜻이고, 모형이 이제 실물과 같다는 뜻은 아닙니다. 묶음이나 정해지지 않은 값이 남아
`after` 가 `misfit_limit` 를 넘으면 `warnings` 에 "적용할 값만 넣은 모형은 아직 맞지 않습니다"가 나옵니다.
`calculated_points` 는 계산한 **서로 다른 점**의 수입니다 (한 점 = 값 한 벌로 구간들을 계산한 것. 이미 계산해 둔 점을 다시 쓴 것은 세지 않습니다).

**단계를 나눴을 때**: `stages` 에 단계마다 `name` `folder` `status` `accepted` `error` `model_jitter` `segments` `method` 가 나오고, `parameters` `columns` `groups` 의
줄마다 `stage`(단계 이름)가 붙습니다. `accepted` 는 **하나라도** 채택되면 true 이고(종료 코드 0), 채택되지 않은 단계의 값은 `apply` 가 false 입니다.
그 까닭은 `accepted` 가 true 여도 `rejected_because` 에 `[단계] …` 로 남습니다. 맨 위의 `error` 는 단계들의 제곱평균제곱근입니다.
`comparison.csv` 에는 `stage` 열이 더해집니다.

| `verdict` | 뜻 | `value` | `apply` |
|---|---|---|---|
| `determined` | 원하는 정밀도로 정해짐 | 찾은 값 | true (센서 값은 모형에 자리가 없어 false) |
| `group` | 다른 값과 함께 바꾸면 결과가 같아 **묶음으로만** 정해짐. 짝은 `groups` | 찾은 값 (하나씩은 믿을 수 없음) | false (`apply_groups` 로 바꿈) |
| `undetermined` | 정해지지 않음 | **처음 값 그대로** | false |

`reason`: `no_effect` 값을 범위 끝까지 바꿔도 결과가 같음 · `weak` 영향이 잡음에 묻힘 · `correlated` 묶임 · `varies` 기록마다 다른 값을 가리킴 ·
`several_solutions` 똑같이 잘 맞는 다른 답이 있음 · `prior` 기록이 아니라 미리 아는 값으로 정해짐

**채택하지 않는 경우** (`rejected_because` 에 모두 적음)
1. 정해진 값이 하나도 없음, 또는 정밀 맞추기가 끝나지 않음 (들쭉날쭉한 모형에서 답이 한 곳에 머물지 않을 때도)
2. 찾은 값을 모두 넣어도 남은 오차가 잡음의 `misfit_limit` 배를 넘음 → 모형에 빠진 물리가 있어 구간을 믿을 수 없음
3. 찾은 값이 미리 아는 값에서 크게 벗어남 → 빠진 물리를 그 값이 떠안음. *확인용 기록에서 나아져도 값은 틀릴 수 있습니다*
4. 떼어 둔 기록에서 오차가 줄지 않았거나, 떼어 둔 묶음의 3분의 2 이상에서 나아지지 않음
5. 떼어 두고 확인할 기록이 없음
6. 찾은 값이 범위의 끝에 붙었고, 기록은 그 밖을 뚜렷이(구간 반폭의 1.5 배 넘게) 가리킴 → 범위를 넓히거나, 빠진 물리를 찾아야 함

**구간(`ci95`)** 은 셋 중 가장 넓은 것입니다: 잡음으로 계산한 것(남은 오차만큼 넓힘), 기록을 하나씩 뺐을 때 값이 움직이는 폭(한 걸음 어림),
묶음을 떼고 실제로 다시 맞춘 값들의 폭(묶음이 넷 이상일 때). 기록은 셋 이상이면 기록 단위로, 아니면 구간 단위로 뗍니다 (기록이 둘이면 둘 다 봅니다).
**기록이 둘이나 셋이면 구간이 크게 넓어집니다** (표준오차에 곱하는 수가 많을 때 2, 넷이면 3.2, 셋이면 4.3, 둘이면 12.7). 서로 얼마나 다른지를 두세 번만 보고는 알 수 없기 때문입니다.
이 수는 기록들이 값을 똑같이 알려 줄 때의 것입니다. 길이가 다르거나, 일부 기록만 값을 알려 주거나, 기록 수가 값 수와 비슷하면 그만큼 더 큰 수를 계산해서 씁니다.
기록이 하나뿐이거나 한 기록에만 기댄 값(경고로 알림)은, 그 기록 전체가 함께 틀렸을 가능성이 구간에 들어 있지 않습니다. 같은 실험을 4번 이상 되풀이한 기록을 권합니다.
기록이 둘이면 둘이 우연히 비슷할 때만 폭이 좁아져 채택되므로, 채택된 값이 빗나갈 가능성은 5 % 보다 높습니다 (통째로 어긋난 가짜 기록 100쌍: 채택 22번 중 7번. 기록 셋은 49번 중 5번, 넷은 92번 중 7번).

**계산이 들쭉날쭉한 모형** (붙었다 미끄러지는 접촉, 시간 간격을 스스로 바꾸는 계산 등): 값을 아주 조금 바꿔도 결과가 조금씩 튀는 모형에서는
가장 잘 맞는 한 점이 우연히 고른 점이 됩니다. 맞추기를 마친 뒤 답 둘레를 몇 점 계산해 보아 이런 모형이면, 한 점 대신 **답 둘레 여러 점의 계산을 함께** 써서 다시 풉니다.
- `model_jitter` 에 튀는 크기(측정 잡음의 배수)가 나오고 `warnings` 로 알립니다. 매끈한 모형이면 `null` 입니다. 그것을 알아보는 데 매끈한 모형도 10~20점을 더 계산합니다.
  매끈해도 답의 바로 곁(미분 걸음 안)에서 갑자기 평평해지는 모형은 들쭉날쭉한 것으로 보일 수 있습니다. 그때도 값은 맞고, 계산이 더 들고 구간이 넓어집니다
- 튀는 만큼 `ci95` 가 넓어집니다. 잰 것도 모형처럼 한 번 튀었을 수 있다고 봅니다 (모든 기록이 똑같이 튀면 기록끼리 비교해서는 안 보이므로). 계산하는 점은 값이 다섯이면 100~300점 더 듭니다 (한 점 = 맞추는 구간 전부를 한 번씩)
- 튀는 것이 한쪽으로 치우치지 않는다고 보고 정한 구간입니다. 모형이 평균적으로 틀리면 이 방법으로도 드러나지 않습니다
- 답을 찾은 뒤 값마다 구간 밖을 양쪽으로 점점 멀리 짚어 보고, 모형이 기울기가 말한 대로 변하지 않는 곳에서는 나머지 값을 거기에 맞춰 봅니다.
  기록과 비슷하게 맞으면 그곳까지 구간에 넣고(함께 움직인 값들도) `warnings` 로 알립니다. 더 잘 맞는 곳이 나오면 거기서 다시 맞춥니다. 이런 모양이면 계산이 다시 두세 배 듭니다. (예: 값 5개를 찾는 바퀴 모형에서 정밀 맞추기의 계산은 매끈하다고 볼 때 113 ~ 148번, 들쭉날쭉한 모형으로 다루면 641 ~ 866번. 전역 찾기의 계산은 그대로입니다.) 어느 값부터는 커져도 결과가 거의 같은 모형(접촉의 단단함 등)에서 그런 값은 "정해지지 않음"이 되기 쉽습니다
- 찾은 답에서 계산이 되지 않는 모형이면, 그 가까이에서 실제로 계산해 본 값을 내고 알립니다. 한쪽만 볼 수 있으면 답이 안쪽으로 치우칠 수 있어 구간을 그만큼 넓힙니다
- "훨씬 더 잘 맞는 좁은 자리가 있습니다"라는 경고가 나오면, 그런 자리가 여럿일 수 있어 그 값을 쓰지 않은 것입니다. 값이 대략 어디인지 알면 `min` `max` 를 좁혀 다시 해 보세요
- `error.*.after` 는 찾은 값 한 점의 오차라서 튀는 것이 그대로 들어 있습니다. 튀는 것을 고르게 한 뒤에도 `misfit_limit` 를 넘으면 채택하지 않습니다

**`next_experiments`**: 정해지지 않은 값이 있을 때, 후보 실험(1절)을 더 재면 무엇이 정해지는지(`determines`)와 구간이 몇 배 좁아지는지(`narrows`)를
좋은 순서로 냅니다. 후보가 없으면 어떤 종류의 움직임이 필요한지 말로 적습니다.

`comparison.csv` 는 구간·열·시각마다 잰 값, 처음 모형, 바뀐 모형의 값입니다 (그림용).

## 4. 바깥 계산기 약속

접촉 마찰, 감쇠, 모터 이득은 엔진마다 식이 달라, 그 값을 쓸 프로그램으로 앞 계산을 해야 맞습니다. 어떤 프로그램이든 아래를 지키면 됩니다.

- 실행: `command… --measurement <파일> [--measurement <파일> …] [--input <열> …]`. 여러 개를 띄워 동시에 씁니다. 표준 입력이 닫히면 끝냅니다
- `--input <열>`: identify 파일이 `"role": "input"` 으로 돌린 측정 열의 이름(무늬가 아니라 하나씩). **그 열의 잰 값대로 움직이게 하고 나머지를 계산**합니다
  (예: 잰 바퀴 각으로 몸의 움직임만). 그런 설정이 없으면 이 인자는 붙지 않습니다. 할 수 없는 열이면 `ready` 를 내지 말고 까닭을 표준 오류에 적고 끝내세요.
  `candidate` 구간처럼 잰 값이 없는 곳은 명령으로 계산합니다
- 표준 출력에는 한 줄에 JSON 하나만. 다른 말은 표준 오류로 (결과 폴더의 `work/forward.log` 에 모임)

```
← {"ready": true, "unsupported_columns": ["기록/열"]}
→ {"id": 1, "op": "describe"}
← {"id": 1, "ok": true, "parameters": [{"path": "…", "value": 0.05, "unit": "N*m*s/rad"}]}
→ {"id": 2, "parameters": {"경로": 값}, "segments": ["구간"], "out_dir": "/…"}
← {"id": 2, "ok": true, "series": {"구간": "/…/구간.csv"}}
← {"id": 2, "ok": false, "error": "까닭"}          그 값에서는 계산이 안 됨 → 건너뛰고 계속
```

- 결과 CSV: 시각 열 `t`(측정 파일과 같은 시계, 늘어나는 순서) + 측정 파일과 같은 이름의 열. 시각 간격은 자유 (PhysForge 가 측정 시각으로 보간)
- 결과는 구간의 잰 시각을 열마다 모두 덮어야 합니다 (끝에서 한 걸음, 구간 길이의 5 % 까지는 모자라도 됨). 덮지 못하면 그 값의 계산은 실패로 칩니다
- 센서 지연(`sensor.<열>.delay`)을 찾는 열은 지연만큼 어긋난 시각의 계산을 읽습니다. 그래서 찾는 범위의 **어떤 지연으로도** 계산한 시각 안에 드는 측정값만 비교하고
  (구간 양 끝이 조금 빠지며, 몇 개인지 경고로 알림), 범위 안의 어떤 지연으로도 열 전체를 덮지 못하는 계산은 실패로 칩니다
- `parameters` 에 없는 값은 처음 값으로 되돌려 계산합니다 (앞 요청의 값이 남으면 안 됨)
- 같은 값에는 같은 결과를 냅니다. 죽거나 `timeout` 초 동안 답이 없으면 그 값은 실패로 치고 새로 띄웁니다

진행(`--progress jsonl`)도 한 줄에 JSON 하나입니다: `{"event": "stage", "stage", "message"}`,
`{"event": "progress", "stage", "points", "error", "fraction", "parameters"}` (단계를 나눴으면 `"part"` 에 단계 이름), 끝에 `{"event": "done", "accepted", "status", "file"}`
또는 `{"event": "stopped", "message"}`. SIGINT · SIGTERM 으로 멈추면 계산한 것이 남아 `--resume` 으로 이어 합니다.
이어 할 때 기록, 조건, 프로그램과 그 인자로 적은 파일(스크립트), `forward.files` 의 파일이 바뀌었거나 처음 값의 계산 결과가 전과 다르면 처음부터 계산하고 알려 줍니다.
그 밖의 파일(스크립트가 불러오는 다른 모듈 등)을 고쳤다면 `--resume` 없이 다시 실행하세요.

## 5. 내장 계산이 아는 측정

`forward.type` 이 `builtin` 이면 조건 파일의 `physics` 에 따라 아래를 비교합니다. 모형이 계산하지 못하는 열은 빼고 알려 줍니다.

| `physics` | 시간 기록 (`series`) | 값 하나씩 (`segments[].values`) |
|---|---|---|
| `motion` | `joint_position` `joint_velocity` `joint_torque` `motor_current`(`target` 관절), `body_position` `body_velocity` `body_angular_velocity`(`axis`), `body_yaw` | — |
| `mechanical` | — | `displacement` `strain` `response`(`target` 또는 `position`, `axis`), `reaction`(`target`, `axis`), `natural_frequency`(`mode`) |
| `cfd` | — | 아래 표 |

명령(`role: "input"`, motion 만): `joint_position_command` `joint_velocity_command` `joint_torque_command`(관절), `actuator_command`(모터),
`body_velocity_command`(`axis` `x` `yaw`). 잰 `joint_position` 도 넣을 수 있습니다: 그 관절은 잰 각대로 움직이고(표본 사이는 매끄럽게 이음)
모터·접촉이 그 움직임을 바꾸지 못하며, 그 관절의 각도·속도·토크는 비교하지 않습니다. 자세히: [MOTION.md](MOTION.md) 3절, [MECHANICAL.md](MECHANICAL.md) 3절.

**`cfd`** (정상 유동)

| `quantity` | 다른 키 | 단위 |
|---|---|---|
| `velocity` | `position`, `axis`(없으면 크기) | m/s |
| `pressure` | `position`, `reference`(기준 자리를 적으면 그 차이) | Pa |
| `temperature` | `position` (물체 안도 됨) | K |
| `pressure_drop` | 입구와 출구 사이 | Pa |
| `force` | `target`(벽 이름, 없으면 물체들), `axis` | N |
| `mass_flow`, `volume_flow` | `target`(입구·출구) | kg/s, m³/s |
| `heat_rate`, `wall_temperature` | `target`(벽) | W, K |
| `max_temperature` | — | K |

2D 계산의 힘·유량·열은 깊이 1 m 기준입니다. 구간마다 `set` 으로 속도 같은 조건을 바꿔 여러 실험을 한 번에 맞춥니다.
유체 계산은 하나가 오래 걸리므로 찾을 값을 적게 하고 격자를 거칠게 해서 먼저 돌려 보세요. 수렴하지 않은 계산은 그 값을 건너뜁니다.

## 6. 화면에서

도구 모음의 **⇆ 역계산**. 고른 해석이 앞 계산이 됩니다(파일로 저장한 설정은 "설정 열기"로, 바깥 계산기를 쓰는 설정도 열립니다).
측정 파일을 넣고, 구간을 두 번 눌러 확인용으로 떼어 두고, 찾을 값을 고르고, "찾기 시작". 채택되면 "찾은 값을 해석에 넣기"가
**복사본**을 만들어 값을 넣습니다. 단계를 나누려면 "＋ 단계…"로 단계를 더하고, 단계마다 찾을 값과 "잰 열 쓰임새…"(비교 · 모형에 넣기 · 안 씀)를 정합니다. 처음 해석은 그대로 남습니다. 결과 폴더의 `identify.json` 은 명령줄에서도 같은 결과를 냅니다.
