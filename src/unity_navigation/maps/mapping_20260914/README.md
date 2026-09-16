# mapping_20260914 — 맵핑 결과물 (revision 2)

2026-09-14에 생성된 SLAM 맵핑 산출물이며, 2026-09-16 LIMO의
`/home/wego/Mapping` 폴더가 새 운영 기준임을 확인했다. `Mapping.pgm`은 해당
폴더의 `mapping.pgm`으로 갱신한 2번째 개정판이다. 해상도와 원점, 43개 고유
Waypoint 좌표는 유지되며 점유격자 8,865픽셀이 이전 사본과 다르다.

## 포함 파일

| 파일 | 설명 |
|---|---|
| `Mapping.pgm` | 점유격자 지도 이미지 revision 2 (516x746, greymap) |
| `Mapping.yaml` | `map_server` 로드용 메타데이터 (`image: Mapping.pgm`, `resolution: 0.05`, `origin: [-13.7796, -22.9705, 0.0]`) |
| `Mapping_poses.txt` | 맵핑 주행 중 추정 경로 (TUM 포맷: `timestamp x y z qx qy qz qw id`, 1630개 포즈) |
| `Mapping.pcd` | RViz 실행용 3D 포인트클라우드 (Git LFS 대상) |
| `Mapping.ply` | 기존 Git LFS 3D 포인트클라우드 포인터. 새 운영 cloud는 아직 저장소에 동기화하지 않음 |

## 참고

- 새 운영 PCD는 LIMO의 `/home/wego/Mapping/mapping.pcd`와 동일한 파일로
  `Mapping.pcd`에 포함했다(SHA-256
  `eea131177b109a6d1ab7bc60403f9bd4c17c6ea839feaaa2207e04593d0ce70c`).
  현재 개발 PC에는 Git LFS 클라이언트가 없어 기존 `Mapping.ply` 포인터는
  새 PLY object로 바꾸지 않았다. PLY는 실행에 필요하지 않다.
- 맵핑 원본 영상(`Mapping.webm`, `rviz2_view.webm`)은 용량 문제로 이 커밋에는 포함하지
  않았다. 필요 시 별도 공유 경로를 확인할 것.
- `Mapping.yaml`의 `origin`은 `Mapping.pgm` 좌하단 기준 맵 프레임 원점이며,
  `frame_id`는 `map_catalog` 스키마 기준 `"map"`으로 취급한다.
