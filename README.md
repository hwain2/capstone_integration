# capstone_integration

항공드론 캡스톤디자인 3조 우전자팀. GPS·RF가 끊긴 환경에서 드론이 라바콘을 찾고, 광통신으로 위치를 로버에 전달해 로버가 도착하는 임무의 코드 모음.

## 폴더
| 폴더 | 내용 |
|---|---|
| `drone/` | 드론 탑재 컴퓨터(Jetson)용 코드: 로버 추종(`follow_rover_v2.py`), 라바콘 추적, SIYI A8 짐벌 제어, 짐벌 LiDAR 조준 |
| `tools/` | 실기체 시험·보정 도구: A8 화각·지연 측정, 짐벌(SimpleBGC) 보정·점검, 레이저 정렬 진단. 실행 기록은 `tools/logs/` |
| `tests/` | 짐벌 LiDAR 조준 PC 모의 시험, TF03 패킷 파서 시험 |
| `firmware/` | 짐벌 보드(SimpleBGC) 펌웨어 2.2b2 백업과 파라미터 |
| [`docs/hardware/`](docs/hardware/) | S500 CAD (Fusion, STEP, STL), BOM, 조립 설명서 및  LiDAR 설치 안내 |

## 주의
- 장비 IP(A8 `192.168.144.25` 등)는 시험 환경 기본값이다. 환경에 맞게 인자로 바꾼다.
- 모터를 움직이는 도구는 프로펠러를 빼고, 짐벌은 짐을 얹은 상태에서 쓴다.
- 이 저장소에는 카메라 영상·사진을 넣지 않는다.
