# tetra_obstacle_data

TETRA DS4-M + D435 depth 장애물 회피 실험 기록입니다. DWB / MPPI / RPP와 서로 다른 inflation 설정이 포함되어 있습니다.

분석 전에 [AGNET.MD](AGNET.MD)와 [상세 인수인계](depth_avoidance/AGNET.MD)를 읽으세요.
코드는 https://github.com/robotDevelop/tetra_depth_fusion 에 있습니다.

## 다운로드

rosbag `.db3`는 Git LFS로 저장합니다. Git LFS 설치 후 다음처럼 받으세요.

```bash
git lfs install
git clone git@github.com:robotDevelop/tetra_obstacle_data.git
cd tetra_obstacle_data
git lfs pull
sha256sum -c DATA_SHA256SUMS
```

웹의 ZIP 다운로드보다는 Git LFS가 설치된 Git clone을 권장합니다.
작은 LFS 포인터 파일만 받은 상태에서는 rosbag 재생이 불가능합니다.
CSV·JSON·설정·인수인계 문서는 일반 Git 파일이며 바로 열 수 있습니다.

## 새 데이터 업로드

현재 이 PC의 데이터 Git 작업 폴더는 `/home/robotdevelop/tetra_experiments`입니다.
기록을 종료한 뒤 해당 폴더에서 추가·커밋·push합니다. `.gitattributes`가 `.db3`와 `.mcap`에 LFS를 적용합니다.
이전 대용량 일반 Git 커밋은 로컬 `backup/pre-lfs-data-709b688` 브랜치로 보존했으며 원격에 올리지 않습니다.

DATA_SHA256SUMS는 최초 업로드 데이터의 무결성 확인용입니다. 새 데이터는 별도로 해시 목록을 갱신해야 합니다.
원본 측정값은 변경하지 않았습니다. 요약의 succeeded는 Nav2 결과이며 실제 무충돌 판정과 다릅니다.
