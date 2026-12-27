# 참고한 프로그램과 출처

PhysForge 를 만들 때 쓰거나 참고한 것을 모았습니다. 값마다 어디에서 왔는지는 [MECHANICS.md](../MECHANICS.md)(영문)와
`mechanics.json`, 함께 배포되는 프로그램의 라이선스는 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) 에 있습니다.
"estimated"(어림)라고 적힌 값은 출처가 있는 값이 아니라 직접 정한 값입니다.

## 1. 계산에 쓰는 프로그램

| 프로그램 | 쓰는 곳 |
|---|---|
| Python, NumPy, SciPy | 모든 계산 (희소 행렬 풀이, 보간, 최적화의 부분) |
| OpenCASCADE (cadquery-ocp) | STEP·IGES·BREP 읽기, DXF 윤곽 합치기 |
| ezdxf | DXF 파일 읽기 |
| Netgen | CAD 모양의 구조 격자 |
| MuJoCo 3.3.0 | 운동 모듈의 계산 전부 (강체·관절·접촉·모터) |
| Matplotlib, Tcl/Tk, Pillow | 그래프와 화면 |

유체, 구조, 역계산, 도면 정리의 계산 코드는 이 저장소에서 새로 작성했습니다. 다른 해석 프로그램의 코드는 들어 있지 않습니다.

## 2. 있으면 불러 쓰는 프로그램, 읽고 쓰는 형식

- **CFX**: 사용자 PC 에 설치되어 있을 때만 그 명령줄 도구(`cfx5cmds`, `cfx5export`)를 부릅니다. 설정은 CCL 글, 결과는 EnSight Gold 형식으로 주고받습니다.
- **ODA File Converter**: 설치되어 있으면 DWG 를 DXF 로 바꾸는 데 씁니다.
- **ParaView**: 구조 결과를 VTU 파일로 내보내 열어 볼 수 있습니다.
- 형식: STEP, IGES, BREP, STL, OBJ, PLY, OFF, 3MF, glTF, DXF, EnSight Gold, VTU, URDF, MJCF

## 3. 값과 설정을 견준 프로그램

- **BaramFlow / OpenFOAM**: SIMPLE 완화계수 0.3 / 0.7 이 새 케이스 기본 틀의 값과 같은지 확인.
- 화면의 작업 흐름(형상 → 격자 → 조건 → 계산 → 결과)은 제작자가 준 설명과 사진에서 출발했습니다. 배치, 이름, 색, 아이콘은 새로 만들었습니다.

## 4. 만드는 데 쓴 도구

- Claude Code (코드와 문서 작성), Codex (독립 검토)
- PyInstaller, Inno Setup, dpkg, GitHub Actions (설치 파일 만들기)

## 5. 유체 계산

| 내용 | 출처 |
|---|---|
| 유한체적법, 완화, 풀이 순서 | S. V. Patankar, *Numerical Heat Transfer and Fluid Flow*, 1980 |
| 완화계수의 권장값 | J. H. Ferziger, M. Perić, *Computational Methods for Fluid Dynamics* |
| SIMPLE | S. V. Patankar, D. B. Spalding, Int. J. Heat Mass Transfer 15 (1972) 1787–1806 |
| SIMPLEC | J. P. Van Doormaal, G. D. Raithby, Numer. Heat Transfer 7 (1984) 147–163 |
| 엇갈린 격자 | F. H. Harlow, J. E. Welch, Phys. Fluids 8 (1965) 2182–2189 |
| k-ω SST 난류 모델 | F. R. Menter, AIAA J. 32 (1994) 1598–1605; F. R. Menter, M. Kuntz, R. Langtry, *Ten Years of Industrial Experience with the SST Turbulence Model*, 2003 ※ |
| 자동 벽 처리 | F. Menter, T. Esch, *Elements of Industrial Heat Transfer Predictions*, 2001 ※ |
| 난류 프란틀 수 | W. M. Kays, M. E. Crawford, *Convective Heat and Mass Transfer* |

## 6. 구조와 운동 계산

| 내용 | 출처 |
|---|---|
| 유한요소법 | O. C. Zienkiewicz, R. L. Taylor, *The Finite Element Method*; T. J. R. Hughes, *The Finite Element Method* |
| 적분점 | D. A. Dunavant, Int. J. Numer. Methods Eng. 21 (1985) 1129–1148; N. J. Walkington, *Quadrature on Simplices of Arbitrary Dimension*, 2000 ※ |
| 큰 모형의 풀이 | P. Vaněk, J. Mandel, M. Brezina, Computing 56 (1996) 179–196 |
| 고유 진동수 | A. V. Knyazev, SIAM J. Sci. Comput. 23 (2001) 517–541 |
| 부착면 사이 강성 | R. J. Guyan, AIAA J. 3 (1965) 380 |
| 응력 오차 어림 | O. C. Zienkiewicz, J. Z. Zhu, Int. J. Numer. Methods Eng. 24 (1987) 337–357 |
| 운동 계산 | E. Todorov, T. Erez, Y. Tassa, IROS 2012, 5026–5033; MuJoCo 문서 <https://mujoco.readthedocs.io> |
| 기록을 잇는 곡선 | F. N. Fritsch, R. E. Carlson, SIAM J. Numer. Anal. 17 (1980) 238–246 |

## 7. 역계산

| 내용 | 출처 |
|---|---|
| 넓은 범위 찾기 (CMA-ES) | N. Hansen, *The CMA Evolution Strategy: A Tutorial*, arXiv:1604.00772 |
| 가까운 곳 맞추기 | D. W. Marquardt, J. SIAM 11 (1963) 431–441 |
| 오차 구간의 확률 식 | J. W. Craig, MILCOM 1991, 571–575 |
| 계산이 들쭉날쭉한 모형 | N. K. Chada, Y. Chen, D. Sanz-Alonso, arXiv:2010.13299; C. Cartis 외, arXiv:1804.00154; J. Larson, M. Menickelly, J. Shi, arXiv:2401.10121 |

들쭉날쭉한 모형을 다루는 방법을 정할 때 다음 논문도 읽었습니다. 그대로 쓰지는 않았습니다.

- O. R. A. Dunbar 외, *Ensemble Inference Methods for Models With Noisy and Expensive Likelihoods*, arXiv:2104.03384
- H. J. T. Suh, T. Pang, R. Tedrake, *Bundled Gradients through Contact via Randomized Smoothing*, arXiv:2109.05143
- H. Kim 외, *Online Friction Coefficient Identification for Legged Robots on Slippery Terrain Using Smoothed Contact Gradients*, arXiv:2502.16843

여러 방법을 묶은 방식과 그 숫자는 직접 정한 것이라, 위 논문들이 이 방법의 정확도를 보장하지는 않습니다.

## 8. 모양과 도면

| 내용 | 출처 |
|---|---|
| NACA 4자리 날개 | I. H. Abbott, A. E. von Doenhoff, *Theory of Wing Sections* |
| 곡선 (베지어, NURBS) | L. Piegl, W. Tiller, *The NURBS Book*; de Boor 의 알고리즘; G. Farin 의 끝점 곡률 식 |
| 꼭 필요한 자리만 고르기 (QuickXplain) | U. Junker, AAAI 2004 ※ |

## 9. 물성 값

| 내용 | 출처 |
|---|---|
| 공기 15 °C | 국제 표준 대기 / U.S. Standard Atmosphere 1976 |
| 물 20 °C | 밀도: IAPWS-95 (W. Wagner, A. Pruß, J. Phys. Chem. Ref. Data 31 (2002) 387–535), 점성: IAPWS 2008 (M. L. Huber 외, J. Phys. Chem. Ref. Data 38 (2009) 101–125) |
| 공기 25 °C, 물 15 °C, 열 물성 | 표준 물성표 (예: Y. A. Çengel, J. M. Cimbala, *Fluid Mechanics*, 표 A-3, A-9) |
| 알루미늄, 강 | 흔히 쓰는 편람 값 (예: ASM Metals Handbook, MatWeb) |
| PLA, ABS, 감쇠비 | 출처 없이 어림한 값. 재서 바꾸어야 함 |

## 10. 맞는지 확인할 때 쓴 데이터

| 확인한 것 | 출처 |
|---|---|
| 뚜껑이 움직이는 공동 유동 | U. Ghia, K. N. Ghia, C. T. Shin, J. Comput. Phys. 48 (1982) 387–411, 표 I·II |
| 난류 채널의 마찰 | R. B. Dean, J. Fluids Eng. 100 (1978) 215–223 |
| 정사각 관의 마찰 | R. K. Shah, A. L. London, *Laminar Flow Forced Convection in Ducts*, 1978 |
| 자연대류 | G. de Vahl Davis, Int. J. Numer. Methods Fluids 3 (1983) 249–264 |
| 구멍 뚫린 판의 응력 | Peterson 의 응력 집중 곡선 |
| 평판 사이 유동과 열전달, 보의 처짐과 진동 | 교과서의 이론해 |

## 11. 로봇 플러그인 (`plugins/srf`)

SRF 의 저장소들을 고치지 않고 불러 씁니다 (저장소에 그 코드는 들어 있지 않음):
srf-engine, srf-simulator, srf-localization, srf-tf, srf-viz, opencr-srf, lds03-srf. 그 밖에 MuJoCo, Qt, NumPy, SciPy, ROS 2(옛 기록을 읽을 때만).

## 12. 어디까지 확인했나

- 논문의 제목·학술지·쪽은 2026-12-27 에 Crossref 와 arXiv 의 목록에서 확인했습니다. ※ 표시와 책은 그 목록에서 확인하지 않았습니다.
- 식을 원문과 한 줄씩 대조하지는 않았습니다. 대신 이론해와 위의 데이터로 결과를 확인합니다 ([VALIDATION.md](VALIDATION.md)).
- Ghia 표의 값은 옮겨 적은 것이라 원 논문과 대조가 필요합니다. 한 점(Re = 400, x = 0.9063)은 오기로 보여 판정에서 뺐습니다.
