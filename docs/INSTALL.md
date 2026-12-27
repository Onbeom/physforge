# 설치 안내

PhysForge는 파이썬 없이 바로 실행되는 Windows · Linux 프로그램으로 배포됩니다. 파일은 GitHub **Releases** 에 있습니다. 하나를 고르세요.

| 방법 | 좋은 점 | 파일 |
|---|---|---|
| 1. Windows 설치 프로그램 | 시작 메뉴·바탕화면 바로가기, Windows "앱"에서 제거 | `PhysForge-<버전>-setup-win64.exe` |
| 2. Linux 설치 파일 | 메뉴에 등록, `physforge` · `physforge-cli` 명령, `apt` 로 제거 | `PhysForge-<버전>-linux-amd64.deb` |
| 3. 압축본 (설치 없음) | USB 등 아무 폴더에서 실행, 시스템을 바꾸지 않음 | `PhysForge-<버전>-win64-portable.zip`, `PhysForge-<버전>-linux-x86_64-portable.tar.gz` |
| 4. 소스 실행 | 코드를 고치거나 개발할 때 | 이 저장소 |

지원 환경: Windows 10 / 11, Linux (Ubuntu 22.04 이상, Debian 12 이상). 모두 64비트.

1~3번에는 모든 기능(유체, 구조, 운동, 역계산)이 들어 있습니다. 따로 설치할 것은 없습니다.

## 1. Windows 설치 프로그램

1. GitHub **Releases** 에서 `PhysForge-<버전>-setup-win64.exe`를 받습니다.
2. 실행하면 Windows SmartScreen이 "Windows의 PC 보호" 창을 띄울 수 있습니다.
   아직 코드 서명을 하지 않아서 생기는 경고입니다. **추가 정보 → 실행**을 누르세요.
3. 설치 방식을 고릅니다.
   - **나만 설치 (권장)**: 관리자 권한이 필요 없습니다. 기본 위치 `%LOCALAPPDATA%\Programs\PhysForge`.
   - **모든 사용자용 설치**: 관리자 권한이 필요합니다. 기본 위치 `C:\Program Files\PhysForge`.
4. **설치 위치 선택** 화면에서 원하는 폴더를 고릅니다 (예: `D:\Tools\PhysForge`). 어느 폴더든 됩니다.
5. **시작 메뉴 폴더**와 **바탕화면 바로가기** 여부를 고릅니다.
6. 설치가 끝나면 "PhysForge 실행"을 체크한 채 마침을 누르면 바로 열립니다.

시작 메뉴 **PhysForge** 폴더에 생기는 것:

| 바로가기 | 하는 일 |
|---|---|
| PhysForge | 프로그램 화면 |
| PhysForge 명령줄 (엔진) | 명령 프롬프트에서 `PhysForgeCLI.exe` 도움말을 띄움 ([CLI.md](CLI.md)) |
| PhysForge 예제 조건 파일 | 예제 JSON 폴더 |
| PhysForge 문서 | 이 문서들 |
| PhysForge 제거 | 프로그램 제거 |

### 제거
Windows **설정 → 앱 → 설치된 앱 → PhysForge → 제거**, 또는 시작 메뉴의 **PhysForge 제거**.
사용자가 저장한 프로젝트·결과 파일(기본: `문서\PhysForge`)은 지워지지 않습니다.

### 조용한(무인) 설치
관리 도구에서 여러 PC에 설치할 때:
```
PhysForge-0.3.0-setup-win64.exe /VERYSILENT /CURRENTUSER /DIR="D:\Tools\PhysForge" /TASKS="desktopicon"
```

## 2. Linux 설치 파일 (Ubuntu, Debian)

1. GitHub **Releases** 에서 `PhysForge-<버전>-linux-amd64.deb`를 받습니다.
2. 받은 폴더에서 설치합니다 (필요한 시스템 패키지도 함께 설치됩니다).
   ```
   sudo apt install ./PhysForge-0.3.0-linux-amd64.deb
   ```
3. 프로그램 메뉴의 **PhysForge** 를 누르거나 터미널에서 `physforge` 를 실행합니다. 명령줄 엔진은 `physforge-cli` 입니다 ([CLI.md](CLI.md)).

프로그램은 `/opt/physforge` 에 설치됩니다. 제거: `sudo apt remove physforge` (사용자가 저장한 파일은 지워지지 않습니다).

## 3. 압축본 (설치 없이)

Windows:

1. Releases에서 `PhysForge-<버전>-win64-portable.zip`을 받습니다.
2. 원하는 폴더에 압축을 풉니다 (예: `D:\Tools`). `PhysForge` 폴더가 생깁니다.
3. `PhysForge\PhysForge.exe`를 더블클릭합니다. 명령줄 엔진은 같은 폴더의 `PhysForgeCLI.exe`입니다.
4. 바로가기가 필요하면 `PhysForge.exe`를 오른쪽 클릭 → **바탕화면에 바로가기 만들기**.
5. 지울 때는 폴더를 통째로 지우면 됩니다.

> 압축을 풀지 않은 채 zip 안에서 바로 실행하면 동작하지 않습니다. 반드시 먼저 풀어 주세요.

Linux:

```
tar xzf PhysForge-0.3.0-linux-x86_64-portable.tar.gz
./PhysForge/PhysForge
```

## 4. 소스에서 실행

Python 3.10 이상 (tkinter 포함된 공식 설치본)이 필요합니다. Ubuntu·Debian 은 `sudo apt install python3-tk python3-venv` 도 합니다.

```
git clone https://github.com/Onbeom/physforge.git
cd physforge
pip install -r requirements.txt
python main.py                 # 화면
python main.py run examples\cavity.json -o results   # 명령줄
```

구조·운동 해석에 필요한 것 (소스로 실행할 때만. 설치 파일에는 들어 있음):

```
pip install mujoco==3.3.0      # 운동 해석. Apache-2.0, 약 11 MB
pip install netgen-mesher      # CAD 모양의 구조 해석. LGPL-2.1, 약 37 MB (상자 모양은 없어도 됨)
```

## 받은 파일 확인 (선택)

`SHA256SUMS.txt`의 값과 비교합니다. PowerShell:
```
Get-FileHash .\PhysForge-0.3.0-setup-win64.exe -Algorithm SHA256
```
Linux: `sha256sum --ignore-missing -c SHA256SUMS.txt`

## 문제 해결

| 증상 | 해결 |
|---|---|
| "Windows의 PC 보호" 경고 | 추가 정보 → 실행 (서명 전 프로그램이라 생김) |
| 실행 후 창이 늦게 뜸 | 첫 실행은 백신 검사 때문에 10~20초 걸릴 수 있습니다 |
| 결과·일괄 계산 저장이 안 됨 | 쓰기 권한이 있는 폴더(예: 문서)를 고르세요. Program Files 안에는 저장할 수 없습니다 |
| 글자가 깨져 보임 | 한글 글꼴이 필요합니다. Windows 는 기본 글꼴(맑은 고딕), Linux 는 `sudo apt install fonts-noto-cjk` 또는 `fonts-nanum` |
| 3D 계산이 매우 느림 | 셀 수를 줄이세요. 3D는 수만 셀부터 느려집니다 (격자 단계에 예상 시간이 표시됩니다) |
