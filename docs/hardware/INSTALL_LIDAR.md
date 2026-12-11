# 젯슨 1호기에 라이다 짐벌 제어 코드 넣기

노트북에서 `젯슨에_설치.bat`를 더블클릭하면 된다. 노트북의 Claude Code에게 맡기려면 "INSTALL_LIDAR.md 읽고 젯슨에 라이다 짐벌 코드 넣어줘"라고 한다.

## 0. Claude Code가 지킬 것
- 답은 한국어로 짧게 한다.
- 젯슨에서 바꾸는 곳은 `~/rover_tracking`과 `~/lidar_pkg`뿐이다. `~/capstone`, `~/venv`, 시스템 패키지는 건드리지 않는다.
- `pip install`, `apt install`, `apt upgrade`, `do-release-upgrade`를 실행하지 않는다. 라이브러리가 없으면 멈추고 사용자에게 알린다.
- 비밀번호는 Claude가 입력할 수 없다. `INSTALL_YOLO.md` 1-2처럼 SSH 키를 한 번 등록하거나, 사용자가 `!`로 직접 실행하게 한다.
- 모터를 움직이는 명령은 사용자가 손·케이블을 치웠다고 답한 뒤에만 실행한다. 대상은 `bgc_gimbal_test.py ... step/repeat --move`와 `run_lidar.sh`이다.
- 프로펠러를 돌리는 명령(`run_*.sh fly`)은 실행하지 않는다.

## 이 묶음에 든 것
| 경로 | 내용 |
|---|---|
| `젯슨에_설치.bat` | 더블클릭용. `deploy_lidar.ps1`을 실행한다 |
| `deploy_lidar.ps1` | 노트북 Wi-Fi 대역에서 젯슨(22번 포트)을 찾아 `~/lidar_pkg`로 복사하고, 설치·점검까지 한다. `-JetsonHost <IP>`로 직접 지정할 수 있다 |
| `jetson/lidar_hw.py` | 실기체 드라이버. `BgcLidarGimbal`(SpeedyBee 2축, BGC3.0 / SimpleBGC 2.2)과 `TF03Serial`이 들어 있다. `follow_rover_v2.py --lidar-scan`이 쓴다. 원본은 `capstone_integration/drone/lidar_hw.py`이며 수정하지 않았다 |
| `jetson/bgc_gimbal_test.py` | 짐벌 단독 시험 도구로 `off`, `info`, `monitor`, `step`, `repeat`가 있다. 원본은 `capstone_integration/tools/`이며 수정하지 않았다 |
| `jetson/lidar_find_ports.py` | `/dev/serial/by-id`의 장치를 열어 TF03(0x59 0x59 프레임)과 BGC(BOARD_INFO 응답)를 가려낸다. 결과는 `lidar_ports.conf`에 저장한다. 모터는 움직이지 않으며, Pixhawk는 건너뛴다 |
| `jetson/tf03_test.py` | `TF03Serial`로 거리, 주기(Hz), 유효 비율을 확인한다 |
| `jetson/lidar_setup.sh` | import, `--lidar-scan` 옵션, dialout 권한, 포트 찾기를 한 번에 점검한다 |
| `jetson/run_lidar.sh` | `run_cone.sh`에 `--lidar-scan --bgc-port --tf03-port`를 붙여 실행한다. 포트는 `lidar_ports.conf`에서 읽는다 |
| `jetson/install_here.sh` | 젯슨에서 `~/lidar_pkg`의 내용을 `~/rover_tracking`에 넣는다. 다른 파일은 `_backup_날짜`에 백업한 뒤 덮어쓴다 |
| `jetson/aim_check.py` | (v2, 12-06) 카메라–라이다 조준 지상 시험. `snap`, `signs`, `laser`, `aim`, `scan`. 비행 코드와 같은 계산을 쓴다. BGC는 DTR/RTS를 내린 채 연다 |
| `jetson/twin_tf03.py` | (v2, 12-06) 가상 TF03. 실물 짐벌 되읽기로 가상 장면(바닥, 라바콘, 판)까지 거리를 만든다. `aim_check.py --virtual-tf03`이 쓴다 |

`roi_scan.py`와 `follow_rover_v2.py`(`--lidar-scan` 포함)는 2026-12-03에 `rover_tracking_only` 묶음으로 이미 설치되어 있다. 내용은 `capstone_integration/drone`과 같다.

## 1. 설치 (모터 안 움직임)
1. 노트북과 젯슨을 같은 Wi-Fi에 연결한다.
2. `젯슨에_설치.bat`를 더블클릭한다. 비밀번호를 물으면 젯슨 1호기 비밀번호를 넣는다.
3. 끝에 아래 줄들이 나오면 성공이다.
   - `OK  roi_scan, lidar_hw import`
   - `OK  follow_rover_v2.py --lidar-scan 옵션 있음`
   - `BGC : /dev/serial/by-id/...`
   - `TF03: /dev/serial/by-id/...`
   - BGC와 TF03을 연결하지 않고 설치만 했다면 "못 찾음"이 정상이다. 연결한 뒤 2-1부터 하면 된다.

## 2. 젯슨에서 시험 (SSH 접속 후 `cd ~/rover_tracking`)
### 2-1. 포트 찾기
```bash
python3 lidar_find_ports.py
```
- `/dev/serial/by-id/...` 고정 이름으로 저장하므로 USB를 꽂는 순서가 바뀌어도 된다.
- 하방 TF02를 뺐으므로 `/dev/ttyUSB0`은 이제 TF02가 아니다. `follow_rover_v2.py`의 기본값(`--bgc-port /dev/ttyUSB1`, `--tf03-port /dev/ttyUSB2`)은 맞지 않을 수 있다. `run_lidar.sh`를 쓰면 이 기본값 대신 `lidar_ports.conf`를 쓴다.

### 2-2. TF03 거리
```bash
python3 tf03_test.py --sec 10
```
- 벽을 향하게 한다. 거리가 줄자와 맞고, 주기가 80 Hz 이상이면 PASS이다.
  - 연속 스윕은 100 Hz를 전제로 한다.

### 2-3. 짐벌 연결과 부호 확인 (모터 안 움직임)
```bash
source lidar_ports.conf
python3 bgc_gimbal_test.py $BGC info
python3 bgc_gimbal_test.py $BGC monitor --sec 30
```
- `info`에서 `REALTIME_DATA: 49 바이트`가 나와야 한다. 2026-11-07 실물에서 확인한 배치이다.
- `monitor`를 켠 채 손으로 짐벌을 움직여 부호를 확인한다. 결과는 PC로 가져와 `lidar_hw.py`의 `ROLL_SIGN`, `PITCH_SIGN`을 맞춘다.
  - 빔을 아래로 숙이면 pitch가 음수(−)로 가야 한다. 지금 코드는 `PITCH_SIGN = -1`로 가정한다.
  - 빔을 기체 오른쪽으로 기울이면 roll이 양수(+)로 가야 한다. 지금 코드는 `ROLL_SIGN = 1`로 가정한다.
  - 반대로 나오면 부호를 바꿔야 한다. 바꾸기 전에는 `run_lidar.sh`를 실행하지 않는다.

### 2-4. 짐벌 응답 (★ 모터 움직임, 손·케이블 치우기)
```bash
python3 bgc_gimbal_test.py $BGC step --move --pitch 0 -15 -30 -45 --csv ~/flights/bgc_step.csv
python3 bgc_gimbal_test.py $BGC repeat --move --pitch -30 --n 5
```
- 정착 시간과 오차가 나온다. 시뮬은 120°/s, τ 0.1 s로 가정했으니 실제 값을 PC로 가져온다.

### 2-5. 전체 실행 (YOLO 묶음과 gimbal_calib.yaml이 있어야 함)
```bash
./run_lidar.sh test
```
- `test`는 드론 모터 명령을 보내지 않는다. 라이다 짐벌 모터는 움직인다.
- 먼저 `yolo_jetson1` 묶음을 설치해야 한다. `run_cone.sh`와 엔진이 필요하다.
- A8 카메라 캘리브레이션 파일 `gimbal_calib.yaml`도 필요하다. 이 파일은 하드웨어팀이 만든다.

## 2-6. 라이다 없이 조준 확인 (v2, 레이저 포인터 + 가상 TF03)
레이저 포인터를 TF03 자리에 빔과 평행하게 고정하고, 약 80 g 추로 무게를 맞춘다. 기체는 책상 위(카메라 높이 약 1 m)에 둔다. 프로펠러는 뺀다.
```bash
python3 aim_check.py snap                                         # 해상도·K (모터 안 움직임)
python3 aim_check.py signs --move --step-wait                     # ★ 레이저가 '오른쪽', '더 아래'로 가는지 눈으로
python3 aim_check.py laser --cam-h 1.10 --a8 0 30 --points 9 --move   # ★ 조준 오차 [deg], 부호·K·고정 오차 판정
python3 aim_check.py aim  --cam-h 1.10 --move --virtual-tf03      # 가상 TF03: 통신·도달·흐름
python3 aim_check.py scan --cam-h 1.10 --a8 0 30 --virtual-tf03 --cone 3.0 0.2 --move   # 가상 라바콘 ROI 스캔 전체
```
- `--cam-h`는 A8 렌즈 중심의 바닥 높이(줄자)이다.
- `laser`는 바닥에 점을 찍는다. 수평 앞(벽)으로는 옆으로 겨눌 수 없다(yaw 축 없음).
- PASS 기준은 모든 점 1° 안이다. FAIL이면 출력이 '거울'(부호), '비례'(K·왜곡), '고정 오차'(레이저 정렬·장착 위치) 중 무엇인지 알려준다.
- 가상 TF03은 부호·장착·캘리브레이션 오차를 못 잡는다. 그건 `laser`로 확인한다.

## 3. 알려진 문제 (원본 코드는 고치지 않음, 승인 받고 고칠 것)
- 모든 실물 값이 미검증이다: 롤·피치 부호, 관절 한계(롤 ±60°, 피치 0~120°), TF03 출력 형식·보율 115200.
- `lidar_hw.BgcLidarGimbal`은 포트를 열 때 DTR/RTS를 내리지 않는다.
  - `bgc_gimbal_test.py`는 DTR/RTS를 내린다. 2026-11-07 실물에서 포트를 열고 닫을 때 BGC가 재부팅된 것을 확인했기 때문이다.
  - 비행 코드가 시작할 때 BGC가 재부팅되어 IMU 초기화(몇 초) 동안 스캔이 틀릴 수 있다. 2-5에서 시작 직후 짐벌이 한 번 늘어졌다 다시 서는지 본다.
- 짐벌 전원은 제품 페이지 기준 12 V(3S) 권장이다. 짐(라이다)을 달지 않은 채 전원을 넣지 않는다.
- (v2) `lidar_hw.py`·`roi_scan.py` 수정안은 이 묶음에 넣지 않았다. 별도 `proposed/수정안.md`를 보고 승인 받은 뒤 적용한다.
