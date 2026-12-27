# PhysForge ↔ SRF 연결부

실물 로봇 기록과 SRF 시뮬레이터의 차이로 물리 값을 찾고, 그 값을 시뮬레이터에 넣기 위한 부분이다.
SRF 쪽 저장소는 고치지 않는다(읽기만). PhysForge 본체와는 파일과 표준 입출력으로만 만난다.

```
ROS 2 기록 ────convert/ros2_bag.py───┐
SRF 기록 장치 ──convert/recording.py──┴▶ measurement.json ──▶ PhysForge 역계산 ◀──한 줄 JSON──▶ srf_forward (SRF 시뮬)
      │                                                            │
      └─convert/error_stats.py─▶ errors.json      시뮬레이터 ◀──parameters.hpp── parameters.json
                                     └──────────▶ 시뮬레이터 (hardware_errors.hpp: 지연 · 끊김 · 센서 오차)
```

| 파일 | 하는 일 |
|---|---|
| `include/physforge_srf/parameters.hpp` | 값의 이름(경로)으로 시뮬 물리 값을 읽고 쓰기, 결과 파일 적용과 되돌리기 |
| `src/srf_forward.cpp` | 바깥 계산기: 값과 구간을 받아 기록의 명령(또는 잰 바퀴 각)을 시뮬에 다시 주고 시간 기록을 낸다 |
| `include/physforge_srf/hardware_errors.hpp` | 실물 장치의 지연 · 끊김 · 센서 오차를 시뮬 보드와 라이다에 씌운다. 값은 설정 파일 하나 |
| `include/physforge_srf/recorder.hpp` | 로봇에서 오간 명령 · 바퀴 각 · **바퀴 전류** · IMU · 라이다를 한 시계로 적는다 (실물 · 시뮬 똑같이) |
| `src/srf_rehearse.cpp` | 실험 계획을 시뮬 로봇으로 미리 해 본다. 답을 정해 두고 되찾아지는지 볼 수 있다 |
| `include/physforge_srf/sim_tuning.hpp` | 켜진 시뮬레이터의 플러그인: 화면에서 보낸 값을 걸음 사이에 넣고 되돌린다. 넣은 값은 파일에 남아 다음에 켤 때 이어진다 |
| `viz/web/` | SRF 웹 화면의 **Sim2Real** 탭과, PhysForge 를 띄우는 일꾼(`workbench.hpp`) |
| `viz/demo/` | 탭을 써 보는 시뮬레이터와 웹 서버. 앱에 다는 본보기이기도 하다 |
| `convert/experiments.py` | 바퀴 치수 · 마찰을 정하는 움직임 24개와 가만히 있기의 계획 (`"use": "candidate"`) |
| `convert/recording.py` | 기록 장치의 폴더 → `physforge.measurement` |
| `convert/error_stats.py` | 기록들 → 지연 · 끊김 · 라이다 · 자이로 오차의 통계 (`errors.json`) |
| `convert/ros2_bag.py` | ROS 2 기록(mcap) → `physforge.measurement`. 구간 나누기, 단위 맞추기 |
| `convert/scan_match.py` | 멈춘 두 자리의 라이다를 겹쳐 몸이 실제로 움직인 양을 잰다 |

## 빌드와 시험

```bash
cmake -B build -DSRF_LIBS_DIR=<srf-engine · srf-simulator · srf-localization · srf-tf 가 나란히 있는 폴더>
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Qt 6.4 이상이 필요하다(srf-simulator 의 팔 달린 로봇이 쓴다). MuJoCo 3.3 이 없으면 srf-simulator 가 첫 설정 때 내려받아 빌드한다.
시험은 파이썬 numpy · scipy 가 필요하고, 기록 변환만 ROS 2 가 필요하다.

모터 보드 · 라이다 라이브러리(opencr-srf · lds03-srf)가 같은 폴더에 있으면 기록 장치를, srf-viz 도 있으면 화면까지 함께 빌드한다.

## 화면에서 쓰는 법

터미널 두 개. 시뮬레이터 하나와 웹 서버 하나를 켜고 브라우저에서 <http://localhost:8080> 의 **Sim2Real** 탭을 연다.

```bash
build/sim2real_simulator --port 9000
```

```bash
build/sim2real_web --robot 127.0.0.1:9000 --port 8080
```

1. **기록** — "녹화 시작"을 누르고 로봇을 몬다(멈췄다 → 움직이고 → 다시 멈추기를 여러 번). "녹화 끝내기"를 누르면 로봇에서 가져와 측정 파일로 바꾼다. 기록마다 맞추기 · 확인용을 고른다. 확인용이 하나도 없으면 결과를 채택하지 않는다
2. **찾을 값** — 설정을 고르고, 값마다 찾을지와 범위를 정한다. 끈 값은 처음 값으로 고정한다
3. **값 찾기** — 남은 오차가 줄어드는 그래프를 보인다. 멈췄다 이어 할 수 있다
4. **결과** — 값마다 전 → 후 · 95 % 구간 · 정해졌는지 · 같은 설정의 다른 풀이가 낸 값, 실물과 두 모형을 겹친 그래프. "시뮬에 넣기"는 채택된 결과만 되고, 정해진 값만 들어간다. "되돌리기"로 하나씩 거둔다

기록 · 결과는 모두 작업 폴더(`PHYSFORGE_WORK`, 없으면 켠 자리의 `physforge/`)에 파일로 남는다: `recordings/` · `measurements/` · `setups/`(내 설정을 두는 곳) · `results/`. PhysForge 를 다른 곳에 두었으면 `PHYSFORGE` 에 그 폴더를 적는다.

실물 없이 처음부터 끝까지 해 보려면 답을 정해 둔 시뮬로 녹화하고, 처음 값의 시뮬로 바꿔 켠 뒤 찾은 값을 넣는다:

```bash
build/sim2real_simulator --port 9000 --errors examples/old_ros2_robot.errors.json --set world.floor.friction=0.22 --set actuator.wheel_left.kv=1.2 --set actuator.wheel_right.kv=1.2
```

내 앱에 달 때는 셋이다. 하나씩 없어도 되고, 없으면 그 단추만 쉰다. 쓰는 모양은 `viz/demo/` 의 두 파일 그대로다.

- 웹 서버: `physforge_srf::viz::register_web_plugin(registry);` (CMake 는 `viz/CMakeLists.txt` 맨 위)
- 로봇: 보드 · 라이다를 `RecordingOpenCr` · `RecordingLds` 로 감싸고 `RecordingService` 를 단다
- 시뮬레이터: `simulator.add_plugin(tuning, slot)` (`SimTuning`)

## 명령줄로 쓰는 법

```bash
source /opt/ros/<배포판>/setup.bash
python3 convert/ros2_bag.py ~/bags/mission_1 ~/bags/mission_2 -o measurements
python3 convert/ros2_bag.py ~/bags/mission_3 -o measurements --use holdout
build/srf_forward --measurement measurements/mission_1/measurement.json
```

SRF 로봇은 엔진에 장치를 넘길 때 `recorder.hpp` 로 감싸면 기록이 남는다(쓰는 법은 그 파일 맨 위). 파일은 따로 도는 스레드가 쓰므로 저장 장치가 멈칫해도 제어는 기다리지 않는다. 그래도 로봇에서는 `/dev/shm` 아래에 적고 끝난 뒤 옮기는 편이 낫다(4분에 약 13 MB). 실물 전에 시뮬로 똑같이 해 볼 수 있다:

```bash
python3 convert/experiments.py -o plan                                  # 앞뒤 1.3 m · 옆 1 m 자리가 필요하다
build/srf_rehearse --plan plan/measurement.json --errors examples/old_ros2_robot.errors.json --set world.floor.friction=0.22 -o recordings/try_1
python3 convert/recording.py recordings/* -o measurements
python3 convert/error_stats.py recordings/* -o errors.json              # 실물 기록이면 그 로봇의 지연 · 오차가 나온다
```

바퀴 치수 · 마찰 · 모터를 두 단계로 찾는 파일은 `examples/wheel_contact.identify.json`.

역계산은 PhysForge 의 `identify` 가 한다. 파일 형식은 [`docs/IDENTIFY_FORMAT.md`](../../docs/IDENTIFY_FORMAT.md) 에 있다.

`srf_forward` 의 약속은 `src/srf_forward.cpp` 맨 위에 있다. `{"id": 1, "op": "describe"}` 를 보내면 찾을 수 있는 값 전부와 지금 값을 준다.

시뮬레이터에서 결과를 넣을 때(시뮬레이션 스레드에서):

```cpp
const auto report = physforge_srf::apply_file(*world.physics(), "parameters.json");  // accepted 가 아니면 아무것도 안 바꾼다
physforge_srf::revert(*world.physics(), report);                                       // 되돌리기
```

## 지연과 오차

- **지연은 언제 얼마나 생길지 모른다.** 그래서 값 하나가 아니라 잰 분포(같은 간격의 분위수)를 적고, 그 안에서 쉬지 않고 바뀌게 한다. 통째로 끊기는 것은 아무 때나 따로 생긴다. 다음 지연을 맞히려 하지 않는다
- 씨앗이 같으면 같은 때 같은 만큼 생긴다. 어떤 프로그램이 지연을 견디는지는 **씨앗을 바꿔 여러 번** 돌려 본다. 같은 명령을 8번: 지연이 늘 같으면 끝나는 자리도 늘 같고, 실물에서 잰 흩어짐을 넣으면 빠른 제자리 회전(약 190도)이 표준편차 2도, 빠른 직진(약 1 m)이 3 ~ 7 mm 흩어진다
- 역계산에서는 `srf_forward --free-delay` 가 움직임마다 지연을 따로 맞춘다. 마찰 · 치수는 아예 잰 바퀴 각에서 시작해(`--input`) 지연과 상관없이 푼다
- `examples/old_ros2_robot.errors.json` 은 옛 ROS 2 구성의 값이다. SRF 로봇은 다시 재야 한다
- 라이다 한 바퀴(0.1초)는 위에서 보아 시계 방향으로 차례로 잰다. 실물이 돌면서 찍은 스캔 165장으로 확인했다

## 알아 둘 것

- **마찰은 두 물체 중 큰 값이 쓰인다**(MuJoCo). 캐스터 마찰 0.001 은 바닥 0.3 에 묻혀 바꿔도 결과가 같다.
- **`actuator.<이름>.lag`**(s)는 목표를 서서히 따라가는 지연, `command.delay` 는 통째로 늦는 지연이다. 둘 다 맞출 때는 관절 기록이 50 Hz 이상이어야 나뉜다.
- **명령부터 몸까지 한 번에 맞추지 않는다.** 바퀴가 명령만큼 안 도는 차이가 바퀴 간격 같은 값으로 샌다(실물 기록에서 0.288 → 0.319 m). PhysForge 의 `stages` 와 `"role": "input"` 으로 나눠 푼다. 그때 `srf_forward` 는 `--input <열>` 로 두 바퀴의 잰 각을 받아 그대로 굴린다(두 바퀴 함께, 다른 열은 안 받는다).
- **마찰을 정하려면** 자로 잰 바퀴 치수, 빠른 움직임(급출발 · 빠른 회전), 팔을 뻗은 자세, 바퀴 전류, 그리고 몸이 실제로 움직인 양(라이다)이 있어야 한다. 바퀴 전류는 속도가 일정한 때의 앞뒤 0.15초 평균으로 견준다
- 마찰 계수와 `world.contact.impratio`(접촉이 얼마나 덜 흐르나)는 서로 흉내 낸다. 하나는 고정한다. 접촉 값을 찾을 때는 `"method": {"step": 0.1}` 로 한다.
- **빠른 움직임은 시뮬에서도 되풀이할 때마다 조금 다르다.** 바퀴가 튀고 미끄러져, 마찰을 0.0001 만 바꿔도 끝 방향이 0.1 ~ 0.3도 달라진다(천천히 도는 움직임은 0). 접촉 계산의 성질이라 없앨 수 없다. 걸음이 0.01 이면 기울기가 이 떨림에 묻혀, 답이 아닌 곳에서 멈춘다(오차가 잡음의 1.7배에서 더 안 줄었다). 0.1 로 크게 한다
- **바퀴 마찰은 PhysForge c770555 (2026-12-26) 부터 믿을 만해졌다.** 답이 0.60 인 시뮬 기록 3개(움직임 72개)를 시작점 셋(0.45 · 1.0 · 1.4)에서 풀면 0.581 · 0.576 · 0.575 이고, 95 % 구간(0.548 ~ 0.609) 셋 모두에 답이 든다. 그 앞 판은 튀는 계산을 구간에 넣지 않아 0.56 ~ 0.74 로 흔들렸고, 0.646 ± 0.035 처럼 답이 구간 밖인 것도 채택했다. 바퀴 반지름 · 간격 · 캐스터 마찰 · 바퀴 저항 · 모터 이득도 셋 모두 답이 구간 안이다
  - 셋 다 답보다 3 ~ 4 % 낮고, 답은 구간의 위쪽 끝 가까이에 있다. 같은 기록을 쓰므로 같은 쪽으로 치우친다: 시작점을 바꿔서는 안 보이고, 기록을 늘려야 줄어든다
  - 기록이 적으면(2개, 움직임 13개) 바퀴 반지름 · 간격 · 두 마찰은 섞여 하나씩은 못 정한다고 나온다. 바퀴 전류가 없어도 두 마찰은 섞인다
- **찾지 않고 고정한 값이 틀리면 다른 값이 떠안는다.** 위의 적은 기록에서 바퀴 마찰을 1.0(답 0.60)으로 끄고 찾으면 바퀴 저항이 0.0781(0.0770 ~ 0.0793)로 채택되는데 답은 0.080 이고, 캐스터 마찰은 정해지지 않는다. 바퀴 마찰만 0.60 으로 바꿔 끄면 바퀴 저항 0.0801 · 캐스터 마찰 0.223(답 0.22)으로 맞는다. 끄는 것은 재거나 따로 확인한 값만
- **찾은 값이 "유효 값"일 수 있다.** 모형에 없는 물리를 다른 값이 떠안으면 오차는 줄어도 실제 치수와 다르다. 잴 수 있는 값(바퀴 간격 등)은 재서 고정하는 편이 낫다.
- `command.delay` 와 `current.<관절>.per_torque` 는 `srf_forward` 만 안다. 시뮬레이터에는 자리가 없어 넣지 않고 알려 준다.
- `convert/ros2_bag.py` 의 단위 보정(`UNITS`)은 turtlebot3_manipulation_hardware 드라이버 것이다. 다른 드라이버의 기록은 이 값을 확인한다.
- 바퀴가 멈췄다 움직이고 다시 멈춘 구간만 쓴다. 라이다가 70 % 넘게 겹치지 않거나, 둘레 벽이 나란하기만 하거나(긴 통로) 같은 모양이 되풀이되어 어느 쪽으로 얼마나 갔는지 정할 수 없으면 뺀다.
- 그리퍼처럼 곧게 미는 관절의 힘 · 전류는 내지 않는다: 시뮬의 힘은 N 이고, 모터 토크로 바꿀 전달비를 모른다.

## 아직 없는 것

- 화면에서 실험 계획(`experiments.py`)대로 로봇을 스스로 움직이기: 지금은 사람이 몬다
- 실물 SRF 로봇의 기록: 지금 있는 실물 기록은 모두 옛 ROS 2 구성이고 바퀴 전류 · 빠른 움직임이 없다
- TurtleBot3 + OpenMANIPULATOR-X 말고 다른 로봇, 평면이 아닌 바닥
