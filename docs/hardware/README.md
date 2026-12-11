# docs/hardware: S500 이중 짐벌 마운트 CAD

Holybro S500 V2 기체에 SIYI A8 mini, TF02-Pro(GIMB-2T), 광통신 GIMB-2T, 하방 카메라, Jetson Orin Nano를 다는 PETG 출력 마운트의 설계 자료입니다.

| 폴더 | 내용 |
|---|---|
| `stl/` | 출력용 STL 17개 (부품당 1개)와 `00_출력목록.txt`(출력 방향, 후가공 메모) |
| `step/` | 부품별 STEP과 전체 조립 STEP |
| [fusion/](fusion/) | [분할 파일 복원 방법](fusion/README.md) ·  Fusion 360 전체 어셈블리(f3d, 약 31 MB) |
| `images/` | 설계 검토용 렌더 그림 |
| `manual/` | 조립 설명서(`S500_조립설명서.html`, 단일 파일) 및 `README_조립순서.md` |
| `bom/` | 부품표·무게·검증 (xlsx) |
| `fusion_scripts/` | 모델을 만든 Fusion 360 Python 스크립트(실행하려면 제조사 STEP이 필요) |

## 출처와 라이선스

- Jetson 케이스(`M_JetsonCaseTray`, `M_JetsonCaseLid`)는 MakerWorld 모델 3445740 "Jetson Orin Nano case for M.2 SSD with heatsink"(디자이너 황씨, CC BY-NC-SA 4.0)을 드론용으로 고친 것입니다. 비상업 용도이며 같은 조건으로 공유해야 합니다.
- Holybro, NVIDIA, SIYI, Benewake, Arducam의 제조사 CAD와 데이터시트는 재배포 조건이 달라 이 저장소에 넣지 않았습니다. 필요하면 각 제조사 사이트에서 받습니다.
- GIMB-2T 댐퍼 형상은 Thingiverse 1955735(benlye, CC BY) SCAD를 참고했습니다.
