# 운동 모듈 — 강체, 관절, 모터, 마찰

여러 몸체가 관절로 이어진 물건(로봇 팔, 차, 진자)이 시간에 따라 어떻게 움직이는지 계산합니다. 계산 엔진은 **MuJoCo 3.3.0** 입니다.
조건 파일의 `physics` 는 `"motion"` 입니다. 모든 값은 SI, 각도는 rad. 코드: `physforge/physics/motion/`.

설치 파일에는 들어 있습니다. 소스로 실행할 때는 `pip install mujoco==3.3.0` (Apache-2.0, 약 11 MB). 없으면 도구 상자에 "(설치 필요)"로 나옵니다.

> **마찰·감쇠·모터 이득의 뜻은 엔진마다 다릅니다.** 찾은 값을 다른 시뮬레이터에 넣으려면 그 시뮬레이터로 앞 계산을 하세요
> ([IDENTIFY_FORMAT.md](IDENTIFY_FORMAT.md) 4절, 바깥 계산기). MuJoCo 3.3 을 쓰는 시뮬레이터와는 식이 같습니다.

예제: `pendulum`, `double_pendulum`, `rover`(두 바퀴 차), `arm`(위치 제어 팔).

## 1. 조건 파일

```json
{"format": "physforge.case", "format_version": "1.0", "physics": "motion", "name": "arm",
 "model": {"file": "robot.urdf", "gravity": [0, 0, -9.81], "timestep": 0.002, "integrator": "implicitfast"},
 "joint": {"shoulder": {"damping": 0.05, "frictionloss": 0.02, "armature": 0.01}},
 "body": {"forearm": {"mass": 0.35, "com_x": 0.11}},
 "geom": {"world": {"friction": 0.6}},
 "actuator": {"shoulder": {"type": "position", "joint": "shoulder", "kp": 20.0, "kv": 0.5, "force": 4.0, "lag": 0.03}},
 "command": {"delay": 0.02},
 "input": [{"quantity": "joint_position_command", "target": "shoulder", "type": "sine", "offset": 0.5, "amplitude": 0.4, "frequency": 0.3}],
 "initial": {"joint": {"shoulder": 0.5}, "velocity": {}},
 "duration": 5.0, "output": {"period": 0.01}}
```

### `model` — 모형

| 키 | 기본값 | 뜻 |
|---|---|---|
| `file` | — | URDF 또는 MJCF 파일 (조건 파일 옆 기준). URDF 의 `package://이름/…` 메시는 위쪽 폴더에서 찾습니다. 그림용(visual) 모양은 읽지 않습니다 |
| `mjcf` | — | 파일 대신 MJCF 글을 그대로 |
| `gravity` | 모형의 값 | 중력 가속도 [m/s²] 3개 |
| `timestep` | 0.002 | 걸음 크기 [s]. 5 ms 보다 크면 경고 |
| `integrator` | 모형의 값 | `euler` · `rk4` · `implicit` · `implicitfast` |
| `free`, `height` | false, 0 | 첫 몸체를 바닥에서 떼어 움직이게 함 (차), 처음 높이 [m] |
| `floor` | false | 바닥(z = 0 평면)을 넣음. 바닥의 마찰은 `geom.world` |
| `settle` | 5 | 차를 먼저 가만히 앉히는 최대 시간 [s]. 멈추면 바로 시작합니다 |
| `preroll` | 1 | 기록과 비교할 때 구간보다 이만큼 먼저부터 명령을 넣고 돌립니다 [s] (차만) |
| `start` | `"fit"` | 기록과 비교할 때 출발 상태를 **잰 값의 불확실함 안에서** 맞춤. `"measured"` 면 잰 값 그대로 |

### 몸체·관절·모터의 값

적은 값만 모형의 값을 바꿉니다. 이름은 모형 파일의 이름이고, 화면의 "몸체 · 관절" 단계와 `identify --describe` 가 모두 보여 줍니다.

| 경로 | 단위 | 뜻 |
|---|---|---|
| `joint.<관절>.damping` | N·m·s/rad (직선 관절 N·s/m) | 점성 감쇠: 속도에 비례하는 저항 |
| `joint.<관절>.frictionloss` | N·m (N) | 마른 마찰: 속도와 무관한 저항 |
| `joint.<관절>.armature` | kg·m² (kg) | 모터·감속기 회전자의 관성 (관절 쪽 값) |
| `joint.<관절>.stiffness` | N·m/rad (N/m) | 관절에 달린 용수철 |
| `body.<몸체>.mass` | kg | 질량. 관성 모멘트도 같은 비로 바뀝니다 |
| `body.<몸체>.com_x` `com_y` `com_z` | m | 무게중심 (몸체 좌표) |
| `body.<몸체>.pos_x` `pos_y` `pos_z` | m | 부모 몸체에서 본 자리 (예: 바퀴 간격) |
| `geom.<몸체>.friction` `torsional` `rolling` | -, m, m | 그 몸체 첫 모양의 미끄럼 · 비틀림 · 굴림 마찰. 바닥은 `geom.world`. 두 모양이 닿으면 큰 쪽을 씁니다 |
| `geom.<몸체>.contact_time` | s | 접촉이 눌렸다 돌아오는 시간 (작을수록 단단함) |
| `geom.<몸체>.radius` | m | 공·원기둥·캡슐의 반지름 (바퀴) |
| `actuator.<모터>.kp` `kv` | N·m/rad, N·m·s/rad | 위치 이득, 속도 이득 |
| `actuator.<모터>.force` | N·m | 낼 수 있는 가장 큰 힘 |
| `actuator.<모터>.lag` | s | 명령을 따라가는 1차 지연 |
| `current.<관절>.per_torque` | A/(N·m) | 토크 → 전류 비 (전류를 쟀을 때) |
| `command.delay` | s | 명령이 모터에 닿기까지의 시간 |

`actuator.<이름>.type`: `position`(힘 = kp·(목표 − 각도) − kv·속도) · `velocity`(힘 = kv·(목표 − 속도)) · `motor`(힘 = 명령).
모형 파일에 이미 있는 모터는 `type` 없이 값만 바꿉니다.

### 명령

| 키 | 뜻 |
|---|---|
| `input[].quantity`, `target`, `axis` | `joint_position_command` · `joint_velocity_command` · `joint_torque_command`(관절 이름), `actuator_command`(모터 이름), `body_velocity_command`(`axis` `x` 또는 `yaw`) |
| `input[].type` | `constant`(`value`) · `sine` · `triangle`(`offset`, `amplitude`, `frequency`, `start`) · `table`(`times`, `values`: 다음 값이 올 때까지 그대로) |
| `drive` | 두 바퀴 제어기 `{"left", "right": 모터, "radius", "track"}`. 차 속도 명령을 바퀴 속도로 바꿀 때 **제어기가 믿는** 치수입니다. 실제 치수(`geom.*.radius`, `body.*.pos_y`)와 달라도 됩니다 — 그 차이가 실제 로봇의 주행 오차입니다 |
| `drag` | 공기·물 저항 `[{"body", "axis", "speed": […], "force": […], "wind"}]` 또는 `"file"`(열 `speed`, `force`). 유체 모듈로 여러 속도에서 구한 힘을 그대로 넣습니다. 힘/속도² 를 보간합니다 |

`initial.joint` · `initial.velocity`: 처음 각도와 속도. 빼면 0 입니다.

## 2. 결과

`이름.result.json`(형식 `physforge.motion_result` 1.0: `summary`, `units`, `values`, `series`), `이름.series.csv`, `이름.case.json`.

열: `t`, `q.<관절>`, `dq.<관절>`, `force.<모터>`, 차라면 `x` `y` `z` `yaw`(±π 에서 끊기지 않음), `energy.potential` `energy.kinetic`.
`output.period` 마다 한 줄. 계산이 발산하면 그 시각까지만 남고 `message` 에 적힙니다.

## 3. 역계산에서 잴 수 있는 것

형식은 [IDENTIFY_FORMAT.md](IDENTIFY_FORMAT.md). `quantity` 와 `target`(관절), `axis`:

| `quantity` | 뜻 |
|---|---|
| `joint_position`, `joint_velocity` | 관절 각도 [rad], 속도 [rad/s] |
| `joint_torque`, `motor_current` | 모터 토크 [N·m], 전류 [A] (`current.<관절>.per_torque` 로 바꿈) |
| `body_position` (`x` `y` `z`), `body_yaw` | 차의 자리 [m] 와 방향 [rad]. 기록의 좌표 원점은 어디든 됩니다 (구간마다 맞춤) |
| `body_velocity` (`x` `y` `z` `yaw`) | 차가 본 속도 [m/s, rad/s] |
| `body_angular_velocity` (`x` `y` `z`) | 차에 붙은 자이로 [rad/s] |

명령(`role: "input"`)은 1절의 명령과 같은 이름입니다. **명령을 준 기록에는 명령도 꼭 넣으세요.**

**잰 관절 각을 모형에 넣기**: identify 파일의 `columns` 에 `"role": "input"` 으로 적은 `joint_position` 열은 명령 대신 쓰입니다. 그 관절은 잰 각대로
움직이고 나머지(차의 몸, 다른 관절)를 계산합니다. 바퀴가 명령만큼 돌지 않는 차에서 바퀴 → 몸만 맞출 때 씁니다
([IDENTIFY_FORMAT.md](IDENTIFY_FORMAT.md) 2-1절). 이때 바퀴 모터의 값은 결과에 영향이 없으므로 앞 단계에서 찾습니다.
`drive.track` 은 명령을 바퀴 속도로 바꿀 때만 쓰입니다. 실제 바퀴 간격은 `body.<바퀴>.pos_y` 입니다.

구간의 시작: 팔·진자는 잰 상태에서 바로 시작합니다. 각도와 속도를 처음 0.15 초의 기록에서 읽고, 그 불확실함 안에서 다시 맞춥니다
(잡음 섞인 출발 속도가 감쇠를 틀리게 만드는 것을 막음). 차는 `preroll` 만큼 앞에서부터 같은 명령으로 돌려 바퀴 속도를 만듭니다.

기록만으로는 정해지지 않는 짝 (결과에 `group` 으로 나옴):
- 진자의 질량과 감쇠·마찰: 셋을 같은 비로 바꾸면 움직임이 같습니다. 질량은 저울로 재서 `prior` 로 넣으세요.
- 제자리 회전만 있을 때 바퀴 반지름과 간격: 직진 기록이 있어야 나뉩니다.

## 4. 검증 (`tests/test_motion.py`)

| 문제 | 정답 | 허용 차이 |
|---|---|---|
| 크게 흔들리는 진자의 주기 | 타원 적분 | 0.001 % |
| 마찰 없는 이중 진자의 에너지 | 그대로 | 1e-7 J |
| 점성 감쇠의 줄어드는 빠르기 | 지수 식 | 1 % |
| 비탈의 물체 가속도, 멈춤 조건 | g(sin a − μ cos a), tan a < μ | 1 %, 5 mm |
| 구르는 바퀴의 거리와 회전 | 반지름 × 각도, 간격 | 1 %, 5 % (바퀴 폭 때문에 실제 간격이 조금 다름) |
| 위치 제어의 처짐 | 무게 / kp | 1e-6 N·m |
| 바퀴 각을 78 ms 마다 재서 다시 넣은 차의 자리와 방향 | 처음 계산 | 3 mm / 0.68 m, 0.004 / 2.66 rad |
| 회전 때 명령의 0.9 배만 도는 차의 바퀴 반지름과 간격 | 32 mm, 288 mm | 0.1 mm, 1.2 mm |
| 저항(속도²)이 있는 낙하 4초의 높이 | v²/g · ln cosh(gt/v) | 1 cm |

바퀴 폭이 있는 원기둥은 한 점이 아니라 선으로 닿아 회전할 때 닿는 자리가 옮겨 갑니다. 실제 고무 바퀴도 비슷하지만 같지는 않으므로,
간격은 `body.<바퀴>.pos_y` 를 찾을 값으로 두고 자로 잰 치수를 `prior` 로 넣어 확인하세요.
