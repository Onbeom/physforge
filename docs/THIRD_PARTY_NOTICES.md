# 함께 배포되는 공개 소프트웨어와 라이선스

PhysForge 자체는 MIT 라이선스입니다 (`LICENSE`).
PhysForge 실행 파일(설치 프로그램·압축본)에는 아래 공개 소프트웨어가 함께 들어 있습니다.
각 라이선스 원문은 설치 폴더의 `licenses` 에 있습니다 (빌드 때 자동으로 복사).

| 구성 요소 | 용도 | 라이선스 |
|---|---|---|
| Python 3.12 런타임 | 실행 환경 | PSF License |
| Tcl/Tk 8.6 (tkinter) | 화면 | Tcl/Tk License (BSD 계열) |
| NumPy | 배열 계산 | BSD-3-Clause (OpenBLAS 등 포함 라이브러리 고지 포함) |
| SciPy | 희소 행렬·선형 해법·보간 | BSD-3-Clause (포함 라이브러리 고지 포함) |
| Matplotlib | 그래프 | Matplotlib License (PSF 계열), 글꼴 DejaVu·STIX 라이선스 |
| contourpy, cycler, kiwisolver | Matplotlib 구성 요소 | BSD |
| fonttools, pyparsing, six | Matplotlib 구성 요소 | MIT |
| packaging | Matplotlib 구성 요소 | Apache-2.0 또는 BSD-2-Clause |
| python-dateutil | Matplotlib 구성 요소 | Apache-2.0 / BSD (이중) |
| Pillow | 그림 저장 | MIT-CMU |
| OpenCASCADE Technology (cadquery-ocp-novtk 로 포함) | STEP·IGES·BREP 읽기 | LGPL-2.1 + OCCT 예외 (별도 DLL·so 파일로 동적 링크, 교체 가능) / 바인딩 Apache-2.0 |
| FreeImage, LibRaw, OpenEXR·Imath, Lerc, libdeflate, OpenJPH (윈도우판만. OpenCASCADE 에 딸린 그림 읽기, PhysForge 는 쓰지 않음) | - | FreeImage Public License 1.0 (GPL 과 둘 중 고름), CDDL-1.0 / LGPL-2.1, BSD, Apache-2.0, MIT |
| fontconfig, FreeType, libpng, libuuid (리눅스판. OpenCASCADE 에 딸림) | - | MIT 계열, FreeType License, libpng License, BSD-3-Clause |
| MuJoCo 3.3.0 (absl-py, etils 포함) | 운동 모듈 | Apache-2.0 (안에 든 라이브러리는 `LICENSES_THIRD_PARTY.md`) |
| Netgen (netgen-mesher) | CAD 모양의 구조 격자. 별도 프로세스로 실행 | LGPL-2.1 (따로 된 파일, 교체 가능) |
| OpenCASCADE Technology (netgen-occt 로 포함) | Netgen 이 씀 | LGPL-2.1 + OCCT 예외 (따로 된 파일, 교체 가능) |
| ezdxf | DXF 읽기 | MIT |
| typing_extensions | ezdxf 구성 요소 | PSF |
| PyInstaller 부트로더 | exe 시작 부분 | GPL-2.0-or-later + 부트로더 예외 (만든 프로그램은 어떤 라이선스로도 배포 가능) |
| Inno Setup | 설치 프로그램 엔진 (윈도우판) | Inno Setup License (설치 프로그램 배포 허용) |
| X11·글꼴·압축 등 시스템 라이브러리 | 리눅스판에 함께 넣는 것 | 저마다 다름 (MIT, BSD, zlib 등). `licenses` 의 `…-copyright` 파일 |

cadquery-ocp-novtk 는 라이선스 원문을 담지 않고 배포됩니다. `licenses/cadquery-ocp-novtk-…` 에 같은 라이선스의 원문(LGPL-2.1, Apache-2.0)을 넣었고,
OCCT 예외 조항의 원문은 아래 OpenCASCADE 소스의 `OCCT_LGPL_EXCEPTION.txt` 입니다.

그 패키지에 딸린 라이브러리의 원문은 `licenses/cadquery-ocp-novtk-libraries` 에 있습니다.
This software uses the FreeImage open source image library (윈도우판). See <https://freeimage.sourceforge.io> for details.
리눅스판에는 FreeImage 자리에 아무 일도 하지 않는 빈 라이브러리가 들어 있습니다. FreeImage 가 끌고 오는 JBIG-KIT 이 GPL 이고,
PhysForge 는 그림 읽기를 쓰지 않기 때문입니다. GPL 라이브러리가 섞이면 빌드가 멈춥니다 (`build_release.check_gpl`).

## LGPL 구성 요소의 소스와 바꿔 끼우기

고치지 않고 그대로 넣었습니다. 모두 따로 된 파일이라 같은 버전끼리 호환되는 다른 파일로 바꿔 끼울 수 있습니다.

| 구성 요소 | 설치 폴더 안의 자리 | 소스 |
|---|---|---|
| Netgen 6.2.2608 | `_internal/netgen`, `_internal/netgen_mesher.libs`, `_internal/pyngcore` | <https://github.com/NGSolve/netgen> (v6.2.2608) |
| OpenCASCADE 7.8.1 (Netgen 이 씀) | `_internal/netgen_occt` | <https://github.com/Open-Cascade-SAS/OCCT> (V7_8_1) |
| OpenCASCADE 7.9.3 (도면 읽기가 씀) | `_internal/OCP`, `_internal/cadquery_ocp_novtk.libs` | <https://github.com/Open-Cascade-SAS/OCCT> (V7_9_3) |

## 검증 데이터
- Peterson 의 응력 집중 곡선(구멍 뚫린 띠, 다항식 계수)을 비교에 씁니다.
- Ghia, Ghia & Shin (1982), J. Comput. Phys. 48, 387–411 의 표 값(사실 데이터)을 출처와 함께 비교에 씁니다.

## 다른 해석 프로그램과의 관계
PhysForge의 계산 코드는 공개 교과서·논문(Patankar 1980, Ferziger & Perić, Menter 2003 등)을 바탕으로
새로 작성했습니다. 다른 상용 해석 프로그램의 코드, 파일, 데이터, 화면 디자인은 포함하지 않습니다.

## 상표

문서와 화면에 나오는 다른 프로그램의 이름(CFX, SolidWorks, AutoCAD 등)은 각 회사의 상표입니다. 파일을 주고받을 수 있다는 것을 알리려고 적었을 뿐,
PhysForge 는 그 회사들과 관계가 없습니다.
