# S500 Fusion 조립 파일 복원

[저장소 ZIP 다운로드](https://github.com/hwain2/capstone_integration/archive/refs/heads/main.zip) 후 압축을 풀고 `docs/hardware/fusion` 폴더를 여세요. `.001`, `.002`, `.003` 세 파일이 모두 필요합니다.

- Windows에서는 `restore.cmd`를 더블 클릭하세요.
- macOS와 Linux에서는 이 폴더에서 `cat S500_full_assembly.f3d.00[123] > S500_full_assembly.f3d`를 실행하세요.

복원한 `S500_full_assembly.f3d`을 Autodesk Fusion에서 여세요. 조립 형상만 확인하려면 [STEP 파일](../step/S500_MOUNTS_assembly.step)을 바로 사용할 수 있습니다.

원본은 31,706,885바이트입니다. SHA-256 검증값은 아래와 같습니다.

`a395c1e9a6a0f6f9fe35c67f1f665867f66e75cd6cd3b388fe82860731f356d7`
