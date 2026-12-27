# regosim: 로버-레골리스 시뮬레이터

어떤 로버든 YAML 파일 하나로 적으면, 달(또는 지구) 흙 위에서 바퀴가 얼마나 미끄러지고 가라앉는지 계산한다.
특정 CAD에 묶여 있지 않으며, 형상은 치수로 적거나 STL/OBJ 파일로 넣는다. 흙 계산은 Project Chrono가 한다.

## 1. 원리
```
로버 운동 (mechanism.py)                      흙 (dem.py 또는 crm.py, GPU)
몸체 6자유도 + 바퀴와 팔의 관절     위치·속도 ->   부품 표면이 흙을 밀어냄
모터, 스프링, 중력, 경사             <- 힘·토크    흙이 무너지고 다져지고 파임
                          0.5 ms마다 주고받음
```
미끄럼 공식이나 침하 공식은 없다. 미끄럼, 침하, 바퀴 자국, 꼬리가 판 골은 모두 계산의 **결과**로 나온다.

| | DEM | CRM |
|---|---|---|
| 흙을 보는 방법 | 알갱이 수십만 개의 충돌과 마찰 | 흙을 연속된 재료로 보고 움직이는 점으로 계산 |
| 구현 | Chrono DEM-Engine 3.2.0 | PyChrono 10.0.0 (SPH 방식 CRM) |
| 정하는 값 | 알갱이 모양, 마찰, 구름저항 | 마찰계수, 밀도, 단단함 |
| 평가 (docs/SOIL_CALIBRATION.md) | 흙마다 다른 설정이 필요. 교차 확인용 | **기본으로 권함.** 설정 하나로 논문 실험 3개와 맞음 |
| 약점 | 느림. 알갱이가 실제 흙(약 0.07 mm)보다 수십 배 큼 | 다져짐(부피 변화)을 계산하지 않음 |

## 2. 쓰는 법
처음 한 번, 서버에 설치한다.
```bash
bash scripts/setup_chrono_rootless.sh crm
```
```bash
bash scripts/setup_chrono_rootless.sh dem
```
장면 파일이 맞는지 본다. GPU가 필요 없다.
```bash
python3 -m regosim check regosim/experiments/moon_rover_example.yaml
```
서버에서 실행한다. 여러 개를 넣으면 차례로 돈다. 결과는 `outputs/regosim/이름/`에 쌓인다.
```bash
bash scripts/chrono_queue.sh add 이름 crm "regosim/experiments/moon_rover_example.yaml --frames 40"
```
```bash
bash scripts/chrono_queue.sh show
```
영상과 실측 비교는 결과 폴더를 PC로 가져와서 만든다.
```bash
python3 -m regosim video outputs/regosim/이름
```
```bash
python3 -m regosim compare outputs/regosim/이름
```
장면 파일을 고치지 않고 값만 바꿀 수도 있다: `--set slope_deg=10 --set motion.speed=0.03`

## 3. 장면 파일
가장 작은 예는 `experiments/moon_rover_example.yaml`이다. 길이는 m, 질량은 kg, 앞은 +x, 왼쪽은 +y, 위는 +z다.

| 항목 | 뜻 |
|---|---|
| `gravity`, `slope_deg`, `side_slope_deg` | 중력 [m/s²], 오르막 경사 [도], 옆으로 기운 경사 [도]. `motion.speed`가 음수면 후진 |
| `soil` | `soils.yaml`의 이름. 값을 바꾸려면 `{like: medium, crm: {mu: 0.65}}`, 명령줄에서는 `--set soil.crm.mu=0.65`. CRM의 수치 설정도 같은 자리에서 바꾼다: `viscosity`(인공 점성, 기본 0.2), `search`(이웃 탐색 간격, 2), `surface`(자유 표면 판정값, 2.4), `dt_share`(시간 간격 비율, 0.4). 기본값을 바꾸는 용도가 아니라 결과가 이 값들에 얼마나 달린지 보는 용도다 |
| `resolution` | 흙 점의 간격 [m]. 비우면 돌기 높이의 절반 (1~10 mm) |
| `rover.parts` | 첫째가 몸체. 나머지는 `parent`(붙는 곳), `at`(위치), `joint`(`motor`, `spring`, `free`) |
| `shape` | `wheel`(반지름, 폭, 돌기), `box`, `sled`(끝이 올라간 썰매), `mesh`(STL/OBJ, `scale: 0.001`이면 mm 파일) |
| `rover.hold` | 시험대처럼 고정할 방향: `x, y, z, roll, pitch, yaw` |
| `motion` | `speed`(바퀴 둘레 속도), `turn`(회전 [rad/s]), `travel`(갈 거리), `drawbar`(뒤로 끄는 힘 / 무게), `slip`(시험대에서 고정할 미끄럼), `steady_stop: true`(값이 더 변하지 않으면 `travel` 전에 끝냄. 바퀴가 한 바퀴는 돈 뒤부터) |
| `sweep` | 값이 다른 로버를 한 흙판에 나란히 놓고 한 번에 계산 |
| `bed` | 흙판 크기. 비우면 로버에 맞춰 정함 |

틀린 이름이나 불가능한 값은 실행 전에 이유와 함께 거절한다.

## 4. 결과 읽는 법
`result.json`의 값은 주행 **후반 절반**의 평균이다. 처음에는 바퀴가 아직 파고드는 중이라 뺀다.

| 이름 | 뜻 |
|---|---|
| `slip` | 1 − 실제 속도 / 바퀴 둘레 속도. 0이면 안 미끄러짐, 1이면 헛돎. 둘레는 장면의 `slip_radius`로 세고, 없으면 돌기 끝으로 센다 |
| `slip_rim`, `slip_tip` | 같은 주행을 림(원통) 반지름과 돌기 끝 반지름으로 센 미끄럼. 논문마다 기준이 달라 둘 다 낸다. 돌기가 반지름의 20 %이면 두 값은 0.14쯤 다르다 |
| `thrust`, `drag`, `drag_load` | 구동 바퀴가 받는 전진 방향 힘, 끌려가는 부품(꼬리 등)이 받는 뒤쪽 힘, 그 부품이 받치는 하중. 모두 무게로 나눈 값. 끄는 힘 없이 정속이면 `thrust − drag = tan(경사)`. 꼬리 달린 로버의 미끄럼은 꼬리 저항이 정한다 |
| `part_force` | 부품별 [전진 방향 힘, 위쪽 힘] / 무게 |
| `pull` | 흙이 앞으로 미는 힘 / 무게. 평지에서 정속으로 달리면 0, 경사 5도에서는 0.087 |
| `sinkage_mm`, `sinkage_moving_mm` | 바퀴 맨 아래가 원래 지면보다 내려간 깊이, 서 있을 때보다 더 내려간 깊이. CRM의 지면은 맨 위 흙 점 층이다 |
| `part_sinkage_mm` | 부품별 침하 (바퀴, 꼬리) |
| `bed.depth_mm`, `bed.surface_mm` | CRM 흙판의 실제 깊이와 맨 위 점 층의 높이. 깊이는 점 간격의 정수배로 맞춰진다(54 mm, 간격 2.5 mm → 55 mm) |
| `held` | 흙이 떠받친 힘 / 무게. **1에서 2 % 넘게 벗어나면 그 결과를 쓰지 않는다** |
| `pull_spread` | 뒤쪽 구간을 셋으로 나눈 값들의 차이. 크면 아직 안정되지 않은 것이므로 `travel`을 늘린다 |
| `steady`, `late` | 주행이 끝날 때 값이 자리를 잡았는지. 바퀴 1/4회전 구간 두 개(끝에서 두 번째와 마지막)의 평균이 `late`이고, 그 차이가 미끄럼 0.03, 견인력 0.02, 침하 0.3 mm 또는 5 % 안이면 `steady`가 참이다(`sim.STEADY`, 정한 값이며 실측 근거는 없음). **`steady`가 거짓인 결과는 너무 짧은 주행의 끝 상태이지 로버와 흙의 성질이 아니다. `travel`을 늘려 다시 돌린다.** 반대로 `steady`가 참이어도 느린 변화는 남아 있을 수 있다: 이 한계로는 바퀴 한 바퀴에 미끄럼 0.1까지의 변화가 통과하며, 논문 실험 넷에 `steady_stop`을 켰을 때 모두 첫 한 바퀴에서 멈췄고 그중 셋은 침하나 미끄럼이 아직 변하고 있었다(2026-12-26). 한계를 다시 정하기 전까지 `steady_stop`은 쓰지 말고 `late`의 두 값을 직접 본다 |
| `wheel_turns` | 구동 중 바퀴가 돈 횟수 |

`bed.surface_mm`이 없는 옛 CRM 결과는 지면을 높이 0으로 가정했는데, 흙판 깊이가 점 간격의 정수배가 아니면 맨 위 점 층이 최대 반 칸 어긋나 있었다(54 mm, 2.5 mm에서 +1 mm). 그 결과는 `regosim.measured.read(폴더)`로 읽으면 침하가 고쳐지고 `slip_rim`, `slip_tip`, `thrust`, `drag`, `drag_load`가 기록에서 채워진다. `python3 -m regosim compare`와 아래 표 도구는 이 함수로 읽는다.

논문 실험 전체를 한 번에 돌리고 실측과 견주는 표를 만든다. 꼬리표(TAG)는 시뮬레이터 설정 하나의 이름이다. (`tools/validate.py`는 이 꾸러미 밖의 도구라서 이 폴더만 담은 저장소에는 없다.)
```bash
python3 tools/validate.py add base
```
```bash
python3 tools/validate.py add search1 soil.crm.search=1
```
```bash
python3 tools/validate.py table base search1
```
표 아래에는 실험별 두 미끄럼, 바퀴 추진력, 끌리는 부품의 저항과 하중, 바퀴 침하가 붙는다. 표에는 실측, 계산, 오차, 믿기 어려운 계산값의 표시(안정되지 않음, `held` 벗어남), 그리고 실험이 흙 설정의 보정에 쓰였는지 확인에 쓰였는지가 함께 나온다(장면 파일 `measured.role`).

## 5. 자율주행 시뮬레이터에 연결
흙을 직접 계산하면 1초 주행에 CRM은 약 2분, DEM은 4분 넘게 걸려, 수백 m 주행에는 쓸 수 없다. 그래서 바퀴 하나를 하중과 미끄럼별로 미리 계산해 표로 만든다.
```bash
bash scripts/run_chrono.sh crm python -m regosim table 내로버.yaml --solver crm --out configs/soil_tables/내바퀴.json
```
`configs/lunar_60n_mission.yaml`의 `terramechanics_1kg`에 `wheel_table: configs/soil_tables/내바퀴.json`으로 적으면 Isaac Sim 주행과 CPU 주행이 모두 이 표를 쓴다.
짧은 거리라면 주행 알고리즘을 흙 계산에 직접 물릴 수도 있다: `Simulation(scene, "crm").run(control=함수)` (10 ms마다 바퀴 속도를 정함).

## 6. 하지 못하는 것
- 돌과 바퀴의 직접 충돌, 울퉁불퉁한 초기 지면. 지금은 평평한 흙판과 일정한 경사만 된다. 돌 충돌은 Isaac Sim이 맡는다.
- 흙이 층마다 다르게 다져진 상태, 정전기, 먼지 날림.
- 흙 값은 지구에서 한 모사토와 모래 시험에 맞춘 것이다. 달 중력에서의 정확도는 실측으로 확인된 적이 없다.
