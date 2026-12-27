# PhysForge 0.3.0

## 받을 파일

| 운영체제 | 설치 파일 | 설치 없이 쓰는 압축본 |
|---|---|---|
| Windows 10 / 11 (64비트) | `PhysForge-0.3.0-setup-win64.exe` | `PhysForge-0.3.0-win64-portable.zip` |
| Linux (Ubuntu 22.04 이상, Debian 12 이상, 64비트) | `PhysForge-0.3.0-linux-amd64.deb` | `PhysForge-0.3.0-linux-x86_64-portable.tar.gz` |

`SHA256SUMS.txt` 로 받은 파일이 온전한지 확인할 수 있습니다. 설치 방법: [docs/INSTALL.md](https://github.com/Onbeom/physforge/blob/main/docs/INSTALL.md)

## 새로 되는 것

- **역계산**: 실제로 잰 기록과 계산의 차이에서 물성치·계수를 찾습니다. 떼어 둔 기록에서 나아질 때만 채택합니다.
- **구조**: 변위·응력, 고유 진동수, 진동 응답, 유체 결과를 하중으로 쓰기
- **운동**: 로봇(URDF·MJCF)의 관절·모터·마찰·접촉
- **리눅스판**이 생겼습니다.

## 고친 것

- 도면(DXF)에서 큰 윤곽의 선이 아주 작은 닫힌 도형을 지나가면 큰 윤곽이 말없이 사라지던 문제
- 도면의 아주 작은 닫힌 도형은 둘러싼 면에 합치고 알려 줍니다
- 도면의 블록, 숨긴 레이어, 벽 옆의 작은 구멍을 잘못 읽던 문제

## 알아 둘 것

- PhysForge 는 MIT 라이선스입니다. 함께 들어 있는 공개 소프트웨어의 라이선스는 설치 폴더의 `licenses` 에 있습니다.
- 코드 서명을 하지 않아 Windows 가 경고를 띄웁니다. **추가 정보 → 실행**을 누르세요.

전체 내용: [docs/CHANGELOG.md](https://github.com/Onbeom/physforge/blob/main/docs/CHANGELOG.md)
