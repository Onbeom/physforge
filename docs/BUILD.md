# 실행 파일·설치 프로그램 만들기 (개발자용)

실행 파일을 만드는 PyInstaller 는 **돌리는 운영체제용만** 만듭니다. 그래서 윈도우판은 윈도우에서, 리눅스판은 리눅스에서 만듭니다.

## 방법 1: GitHub 이 만들게 하기 (권장)

버전 태그(`v0.3.0`)를 올리면 [.github/workflows/release.yml](../.github/workflows/release.yml) 이 윈도우와 Ubuntu 22.04 에서 각각 만들고
점검한 뒤, 두 운영체제의 파일을 한 릴리스에 함께 올립니다. 태그는 `python packaging/publish_github.py` 가 확인을 받고 올립니다.
올리는 커밋과 태그에는 GitHub 계정 이름과 GitHub 의 가림 주소만 적힙니다 (`gh` 로그인이 필요함).
만들기만 해 보려면 GitHub 의 Actions → release → Run workflow (릴리스는 만들지 않음, 파일은 하루 동안 받을 수 있음).

리눅스판을 오래된 Ubuntu 에서 만드는 까닭: 새 리눅스에서 만든 프로그램은 더 오래된 리눅스에서 실행되지 않습니다 (C 라이브러리 버전).

## 방법 2: 직접 만들기

필요한 것:
- Python 3.12 (64비트, tkinter 포함)
- 윈도우: Inno Setup 6 (`winget install JRSoftware.InnoSetup`) — 설치 프로그램을 만들 때만
- 리눅스: Ubuntu 또는 Debian. 화면이 없으면 `xvfb-run -a` 를 앞에 붙임

```
python -m venv .venv
.venv\Scripts\python -m pip install -r packaging\build_requirements.txt     (리눅스: .venv/bin/python …)
.venv\Scripts\python packaging\build_release.py
```

`build_requirements.txt` 는 시험을 돌린 것과 똑같은 버전입니다. 버전을 바꾸면 전체 시험을 다시 돌리세요.

`build_release.py`가 하는 일:
1. 아이콘(실행 때 그려 만듦)과 exe 버전 정보 만들기
2. PyInstaller(`packaging/physforge.spec`)로 `dist/PhysForge/` 만들기
   - `PhysForge` — 화면 프로그램 (콘솔 창 없음), `PhysForgeCLI` — 명령줄 엔진 (윈도우는 `.exe`)
   - 둘은 같은 라이브러리 폴더(`_internal`)를 함께 씁니다
3. (리눅스) GPL 이 딸린 그림 읽기를 빈 라이브러리로 바꾸고, GPL 라이브러리가 없는지 확인 (두 운영체제). `examples`, `docs`, `README.md`, `MECHANICS.md`, `LICENSE`, 라이선스 원문 복사
4. 점검: 만든 명령줄 프로그램으로 유체·구조(Netgen)·운동(MuJoCo) 예제 계산, STEP·DXF 읽기, 화면 프로그램으로 `--screenshot` 그림 저장
5. 압축본: `release/PhysForge-<버전>-win64-portable.zip` 또는 `…-linux-x86_64-portable.tar.gz`
6. 설치 파일: 윈도우는 Inno Setup(`packaging/physforge.iss`)으로 `…-setup-win64.exe`, 리눅스는 `dpkg-deb` 로 `…-linux-amd64.deb`
   (필요한 시스템 패키지는 만든 프로그램에서 찾아 적습니다)
7. `release/SHA256SUMS.txt` — `release/` 에 있는 이 버전의 파일 전부

옵션: `--no-setup`(설치 파일 생략), `--skip-build`(이미 만든 dist 재사용), `--skip-smoke`, `--checksums`(체크섬만 다시).

두 운영체제에서 만든 네 파일을 `release/` 한곳에 모으고 `python packaging/publish_github.py --release-files` 를 실행하면 릴리스에 올립니다.
하나라도 없으면 멈춥니다.

## MuJoCo 와 Netgen

둘 다 설치 파일에 들어갑니다.

- **MuJoCo**: 계산만 씁니다. 그림 기능(glfw, PyOpenGL)은 빼고, `packaging/rthook_mujoco.py` 가 `MUJOCO_GL=disable` 로 끕니다 (사용자가 `egl` 이나 `glfw` 로 정해 둔 PC 에서도).
- **Netgen**: 자기 OpenCASCADE 를 따로 가지고 다닙니다. 도면 읽기가 쓰는 OpenCASCADE 와 섞이지 않게 `_internal/netgen_occt` 폴더에 두고,
  Netgen 은 별도 프로세스에서만 돕니다. Netgen 이 이 파일들을 찾는 목록(`netgen_occt-….dist-info/RECORD`)은 `physforge.spec` 이 새 자리로 고쳐 넣습니다.
- 버전을 바꾸면 `packaging/build_requirements.txt`, [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) 의 소스 주소도 함께 고치세요 (LGPL).

## 윈도우 설치 프로그램 설정 (physforge.iss)
- 설치 폴더 선택 화면 있음 (`DisableDirPage=no`), 기본 `{autopf}\PhysForge`
- "나만 설치 / 모든 사용자 설치" 선택 (`PrivilegesRequired=lowest`, `PrivilegesRequiredOverridesAllowed=dialog`)
- 한국어·영어 화면, 시작 메뉴 바로가기, 선택형 바탕화면 바로가기, 제거 프로그램
- 버전은 `physforge/__init__.py`의 `__version__`에서 가져옵니다

## 버전 올리기
1. `physforge/__init__.py`의 `__version__`, `packaging/physforge.iss` 의 기본값 변경 (`tests/test_packaging.py` 가 서로 맞는지 봄)
2. `docs/CHANGELOG.md`, `docs/RELEASE_NOTES.md` (릴리스 글) 갱신 뒤 커밋
3. `python packaging/publish_github.py --dry-run` 으로 확인하고, `python packaging/publish_github.py` 로 올리기
