# PhysForge — 시뮬레이션 작업대

**형상 → 격자 → 조건 설정 → 계산 → 결과**를 블록으로 이어 가며 유동을 해석하는 데스크톱 프로그램입니다 (Windows, Linux).
유체(CFD) 말고도 구조(선형 탄성·진동)와 운동(로봇의 관절·모터·마찰)을 같은 틀에서 다루고, 실제로 잰 결과에 맞는 물성치·계수를 거꾸로 찾는
**역계산**을 합니다. 운동 계산은 MuJoCo, CAD 모양의 구조 격자는 Netgen 을 씁니다 (설치 파일에 들어 있음).
계산 엔진은 화면과 분리되어 있어 명령줄에서도 그대로 돌아가고, 결과는 다른 프로그램(예: C++ 로봇 시뮬레이터)이
읽을 수 있도록 JSON·CSV로 내보냅니다.

![PhysForge 메인 화면](docs/images/main_window.png)

## 내려받기

| 파일 | 설명 |
|---|---|
| `PhysForge-<버전>-setup-win64.exe` | Windows 설치 프로그램. 설치 폴더를 직접 고르고, 시작 메뉴·바탕화면 바로가기를 만듭니다. |
| `PhysForge-<버전>-win64-portable.zip` | Windows 압축본 (설치 없이 실행) |
| `PhysForge-<버전>-linux-amd64.deb` | Linux 설치 파일 (Ubuntu·Debian). 메뉴와 `physforge` 명령을 만듭니다. |
| `PhysForge-<버전>-linux-x86_64-portable.tar.gz` | Linux 압축본 (설치 없이 실행) |
| `SHA256SUMS.txt` | 받은 파일이 손상되지 않았는지 확인용 |

모두 **[Releases 페이지](https://github.com/Onbeom/physforge/releases/latest)** 에 있습니다. 파이썬이 없어도 됩니다.

- 지원 환경: Windows 10/11 64비트, Linux 64비트 (Ubuntu 22.04 이상, Debian 12 이상)
- 자세한 설치 방법: [docs/INSTALL.md](docs/INSTALL.md)

## 설치 방법 (요약)

1. **Windows 설치 프로그램**: `PhysForge-<버전>-setup-win64.exe`를 실행합니다.
   - 처음에 "모든 사용자용 설치"와 "나만 설치" 중 고를 수 있습니다. 나만 설치하면 관리자 권한이 필요 없습니다.
   - **설치 폴더 선택** 화면에서 원하는 위치를 고릅니다 (기본값: Program Files 또는 사용자 프로그램 폴더).
   - "바탕화면에 바로가기 만들기"를 체크하면 바탕화면 아이콘이 생깁니다.
   - 끝나면 시작 메뉴 **PhysForge** 로 실행합니다. 제거는 Windows 설정 → 앱 또는 시작 메뉴의 제거 바로가기로 합니다.
2. **Linux 설치 파일**: `sudo apt install ./PhysForge-<버전>-linux-amd64.deb` 뒤 메뉴의 **PhysForge** 또는 `physforge` 로 실행합니다.
3. **설치 없이 쓰기**: 압축본을 원하는 폴더에 풀고 `PhysForge` 폴더 안의 `PhysForge.exe`(Linux 는 `PhysForge`)를 실행합니다.
4. **소스로 실행 (개발자)**: Python 3.10 이상에서
   ```
   pip install -r requirements.txt
   python main.py
   ```

Windows SmartScreen이 "알 수 없는 게시자" 경고를 띄우면 **추가 정보 → 실행**을 누르세요 (코드 서명을 아직 하지 않았습니다).

## 문제가 생기면

[Issues](https://github.com/Onbeom/physforge/issues) 에 올려 주세요. 운영체제와 PhysForge 버전, 무엇을 했을 때 어떻게 되었는지, 오류 글이나 화면 그림이 있으면 고치기 쉽습니다.

아직 확인하지 않은 것:
- Windows 설치 프로그램: GitHub 에서 만들고 프로그램의 계산과 화면은 자동으로 점검했지만, 실제 PC 에 설치해 보지는 않았습니다.
- 역계산: 답을 아는 시뮬레이션 기록으로 확인했고, 실제 로봇의 기록으로는 아직 확인하지 않았습니다.

## 사용법 (빠른 시작)

1. 왼쪽 **도구 상자**에서 `예제로 시작 → 공동 유동 (Re=100, 검증용)`을 더블클릭합니다.
2. 흐름도에 생긴 해석 줄에서 블록을 왼쪽부터 차례로 누릅니다.
   - **① 형상**: 계산 영역 크기(m), 2D/3D, 장애물 블록
   - **② 격자**: 방향별 셀 수, 벽 근처를 촘촘히 하는 분포
   - **③ 조건 설정**: 유체(공기·물 등), 층류/난류(k-ω SST), 각 면의 경계조건
   - **④ 계산**: 풀이 방법·완화계수·멈춤 조건 → **▶ 계산 시작**, 잔차 그래프가 실시간으로 그려집니다
   - **⑤ 결과**: 속도·압력·와도 분포와 유선, 중심선 그래프(이론해·Ghia 데이터 비교), 벽·장애물에 걸리는 힘
3. **결과 내보내기**로 JSON·CSV 파일을 저장합니다 (단위 SI, 좌표계, 격자, 형식 버전 포함).

모든 입력 칸에는 기본값이 미리 들어 있어 필요한 값만 바꾸면 됩니다. 블록 왼쪽의 색 띠와 글자가 상태입니다:
✔ 완료 · ▶ 실행 대기 · ⟳ 다시 계산 필요 · ? 입력 필요 · ! 확인 권장.

더 알아보기: [사용 설명서](docs/USER_GUIDE.md)

### 해석끼리 연결하기
한 해석의 블록을 다른 해석 줄로 끌어다 놓으면 그 단계까지(예: 형상·격자) 함께 씁니다.
같은 격자에 점성만 바꾼 해석을 여러 개 비교할 때 편합니다. 블록 오른쪽 클릭 → **연결 끊기**로 따로 쓸 수 있습니다.

### 여러 조건 한 번에 계산
상단 **⇶ 여러 조건 계산**에서 조건 파일 여러 개를 고르거나, 현재 해석의 값 하나(유입 속도, 점성계수, 셀 수 등)를
여러 값으로 바꿔 한꺼번에 계산합니다. 결과마다 JSON·CSV가 저장되고 `batch_summary.csv`에 요약됩니다.

## 명령줄 (화면 없이)

설치 폴더의 `PhysForgeCLI.exe` (또는 소스에서 `python main.py`):

```
PhysForgeCLI templates                       예제 목록
PhysForgeCLI new cavity -o cavity.json       예제 조건 파일 만들기
PhysForgeCLI validate cavity.json            조건 검사
PhysForgeCLI run cavity.json -o results      계산 + JSON/CSV 내보내기
PhysForgeCLI batch a.json b.json -o out -j 2 여러 조건 한 번에
PhysForgeCLI identify robot.identify.json -o out   역계산
PhysForgeCLI cfx-import run_001.out           CFX 설정 → 조건 파일
PhysForgeCLI cfx-results run_001.res -o cmp    CFX 결과 → PhysForge 결과 형식
PhysForgeCLI cfx-export case.json             조건 → CFX-Pre 용 CCL
```

자세히: [docs/CLI.md](docs/CLI.md)

## 지금 되는 것 (0.3.0)

- **형상**: 상자·원기둥(원)·구·NACA 4자리 익형·다각형을 화면에서 만들고 이동·회전·배율·빼기(구멍)로 편집
- **CAD·도면 가져오기**: STEP·IGES·BREP, STL·OBJ·3MF·PLY·OFF·glTF, DXF (DWG 는 무료 ODA File Converter 가 있을 때), 익형 좌표 .dat
  - 그 밖의 전용 형식(SKP, F3D, IPT/IAM/IDW, SLDPRT, CATPart, 3DM 등)은 원래 프로그램에서 STEP/STL 로 내보내라는 안내가 나옵니다
- **격자**: 물체 주변에 셀을 자동으로 모으기, 벽 근처 첫 셀 높이 지정
- **온도**: 강제·자연대류, 고체 열전도와 발열(복합 열전달), 벽 온도·열유속·대류·단열 조건
- **난류 벽 처리**: 벽 해상(y+≈1) 또는 자동 벽함수(y+ 1~300)
- **CFX 연동**: CFX 설정(.out .ccl .def .res)과 결과(.res)를 가져와 비교하고, 조건을 CFX-Pre 용 CCL 로 내보내기
  (CFX 가 설치된 PC 에서 CFX 가 제공하는 변환 도구 cfx5cmds·cfx5export 를 씁니다)
- **구조**: 상자 또는 STEP·STL(Netgen 필요)에서 변위·응력, 고유 진동수, 진동 응답, 부착면 사이 강성. 유체 결과를 하중으로 ([docs/MECHANICAL.md](docs/MECHANICAL.md))
- **운동** (MuJoCo 필요): URDF·MJCF 로봇에 명령을 넣어 움직임 계산. 감쇠·마찰·지연·저항 ([docs/MOTION.md](docs/MOTION.md))
- **역계산**: 잰 기록과 계산의 차이에서 물성치·계수를 찾음. 떼어 둔 기록에서 나아질 때만 채택하고, 기록으로 알 수 없는 값은 알 수 없다고
  말합니다. 다른 프로그램의 시뮬레이터도 앞 계산으로 쓸 수 있습니다 ([docs/IDENTIFY_FORMAT.md](docs/IDENTIFY_FORMAT.md))

## 그 밖의 기능

- 2D·3D 직사각형/직육면체 영역, 안에 놓는 직육면체 장애물
- 비압축성 정상 유동, 유한체적법(엇갈림 격자), SIMPLE / SIMPLEC
- 층류, 난류 k-ω SST (벽 해상, y+≈1 격자 권장)
- 경계조건: 속도 입구(균일·포물선·1/7 멱법칙), 압력 출구, 벽, 움직이는 벽, 대칭면
- 프로젝트 저장/열기(결과 포함), 조건 JSON 저장/불러오기, 결과 파일 다시 열기
- 결과 형식 문서와 C++ 읽기 예제: [docs/RESULT_FORMAT.md](docs/RESULT_FORMAT.md)

아직 없는 것 (다음 단계): 시간에 따라 변하는 유동, 면의 일부 구간별 경계조건(열교환기 입출구 등), 물체 표면에 맞춘 격자(현재는 계단 모양 근사), 구조의 접촉·큰 변형.
계획: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)

## 검증

| 비교 대상 | 결과 |
|---|---|
| 평행평판 층류 이론해 | 속도 분포 오차 0.25 %, 압력 기울기 0.5 % |
| Ghia(1982) 공동 유동 Re=100 (64×64) | 속도 최대 오차 0.008 (뚜껑 속도 기준) |
| 3D 정사각 덕트 마찰계수 fRe=56.9 | 2.6 % 이내 |
| 난류 채널 (k-ω SST) | Dean 상관식 대비 마찰계수 7 % 이내, 로그 법칙 5 % 이내 |
| 난류 채널, 자동 벽함수 (y+ 20~33) | Dean 상관식 대비 3 % 이내 |
| 평판 사이 열전달 Nu (열유속 / 벽 온도) | 8.245 (8.235), 7.533 (7.54) |
| 자연대류 de Vahl Davis Ra=10³, 10⁴ | Nu 1.119 (1.118), 2.259 (2.243) |
| 형상 부피·면적 (원·구·익형·STL·STEP) | 1~5 % 이내 |

자동 테스트: `python -m unittest discover -s tests` — 자세히: [docs/VALIDATION.md](docs/VALIDATION.md)

## 문서

| 문서 | 내용 |
|---|---|
| [docs/CHANGELOG.md](docs/CHANGELOG.md) | 버전별 바뀐 내용 |
| [docs/INSTALL.md](docs/INSTALL.md) | 설치·제거·문제 해결 |
| [docs/USER_GUIDE.md](docs/USER_GUIDE.md) | 화면 구성과 단계별 사용법, 예제 |
| [docs/CLI.md](docs/CLI.md) | 명령줄 사용법, 일괄 계산 파일 |
| [docs/CASE_FORMAT.md](docs/CASE_FORMAT.md) | 조건 파일(JSON) 형식 |
| [docs/MECHANICAL.md](docs/MECHANICAL.md), [docs/MOTION.md](docs/MOTION.md) | 구조·운동 모듈: 조건, 결과, 검증 |
| [docs/IDENTIFY_FORMAT.md](docs/IDENTIFY_FORMAT.md) | 역계산: 측정 파일, 찾을 값, 결과, 바깥 계산기 연결 |
| [docs/RESULT_FORMAT.md](docs/RESULT_FORMAT.md) | 결과 파일(JSON·CSV) 형식, C++ 예제 |
| [docs/VALIDATION.md](docs/VALIDATION.md) | 검증 방법과 결과 |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 프로그램 구조, 새 물리 모듈 붙이기, 다음 계획 |
| [docs/BUILD.md](docs/BUILD.md) | exe·설치 프로그램 만드는 방법 (개발자) |
| [docs/THIRD_PARTY_NOTICES.md](docs/THIRD_PARTY_NOTICES.md) | 함께 배포되는 공개 소프트웨어와 라이선스 |
| [docs/REFERENCES.md](docs/REFERENCES.md) | 참고한 프로그램, 책, 논문, 데이터 |
| [MECHANICS.md](MECHANICS.md) | 사용한 수식·상수와 출처 (영문) |

## 폴더 구조

```
main.py                     시작점 (화면 / 명령줄)
physforge/core              공통 틀: 조건 파일, 모듈 등록, 프로젝트 흐름(상태·연결), 일괄 계산, 역계산
physforge/physics/cfd       CFD 엔진: 격자, 유한체적, SIMPLE, SST, 후처리, 내보내기
physforge/physics/mechanical   구조 엔진: 격자, 10절점 사면체, 해법, 진동
physforge/physics/motion    운동 엔진: URDF·MJCF 모형, 명령·지연·저항 (MuJoCo)
physforge/gui               화면 (Tk + matplotlib)
packaging/                  실행 파일·설치 프로그램 만들기, GitHub 에 올리기
plugins/srf/                SRF 로봇·시뮬레이터와 잇는 플러그인 (소스로 빌드)
docs/                       문서
examples/                   예제 조건 파일
tests/                      검증 테스트
```

## 라이선스

PhysForge 와 `plugins/` 는 [MIT 라이선스](LICENSE)입니다. 설치 파일에 함께 들어가는 공개 소프트웨어는 저마다의 라이선스를 따릅니다
([docs/THIRD_PARTY_NOTICES.md](docs/THIRD_PARTY_NOTICES.md)).
