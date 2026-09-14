# mapping_20260914 — 맵핑 결과물

2026-09-14에 생성된 SLAM 맵핑 산출물이다. `map_catalog.template.yaml`이 정의하는 정식
맵 카탈로그에는 아직 등록하지 않았다(등록 시 필요한 `map_id`/`map_version`/
`yaml_sha256`/`image_sha256`/`frame_id` 등은 이 폴더 내용을 근거로 채우면 된다).

## 포함 파일

| 파일 | 설명 |
|---|---|
| `Mapping.pgm` | 점유격자 지도 이미지 (516x746, greymap) |
| `Mapping.yaml` | `map_server` 로드용 메타데이터 (`image: Mapping.pgm`, `resolution: 0.05`, `origin: [-13.7796, -22.9705, 0.0]`) |
| `Mapping_poses.txt` | 맵핑 주행 중 추정 경로 (TUM 포맷: `timestamp x y z qx qy qz qw id`, 1630개 포즈) |
| `Mapping.ply` | 3D 포인트클라우드 (ASCII PLY, vertex 6,558,259개, xyz+rgb+normal, CloudCompare v2.11.3 생성) |

## 참고

- `Mapping.ply`는 Git LFS로 추적된다(약 424MB). 클론 후 `git lfs pull`이 필요할 수 있다.
- 맵핑 원본 영상(`Mapping.webm`, `rviz2_view.webm`)은 용량 문제로 이 커밋에는 포함하지
  않았다. 필요 시 별도 공유 경로를 확인할 것.
- `Mapping.yaml`의 `origin`은 `Mapping.pgm` 좌하단 기준 맵 프레임 원점이며,
  `frame_id`는 `map_catalog` 스키마 기준 `"map"`으로 취급한다.
