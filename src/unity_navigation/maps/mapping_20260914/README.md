# mapping_20260914 지도 자산

2026-09-16 현재 파일을 직접 확인한 목록이다. 지도 내용과 웨이포인트 좌표는 이번 수정에서 변경하지 않았다.
파일명은 소문자이며 실행 구성도 동일한 이름을 사용한다.
PCD와 PLY는 모두 실제 바이너리 파일로 존재한다. 이전의 “PLY는 LFS 포인터만 있음” 설명을 대체한다.

| 파일 | 바이트 | SHA-256 |
|---|---:|---|
| `mapping.yaml` | 121 | `971c57bc6be12da2c13df47656afc665a0b56214498b973fed1e91ac1a8e039f` |
| `mapping.pgm` | 384,997 | `8dab485781889a431cdef9c0d374d3a0a3b4fdb0d24645daa584ca56b7e7338f` |
| `mapping_poses.txt` | 142,876 | `1aae6f87b9a16ef8bb9b2daa6644d48fdcb2db7eccb86f4efb7186132ad77a7a` |
| `mapping.pcd` | 183,635,348 | `912e3aa18891ee706994ca6842d4f2ab452240484a4aaebc173a3b937e06e4d6` |
| `mapping.ply` | 444,440,001 | `0b17d636e798421b5761b13ded5e0a32f20797b11d5e1ee75482bb0fa6000f14` |

`mapping.yaml`은 map_server 메타데이터, PGM은 점유격자, poses는 기록된 경로,
PCD는 기본 RViz 점군이며 PLY는 별도 점군 자산이다.
현재 로봇의 환경과 일치하는지는 현장 확인이 필요하다.
[루트 README](../../../../README.md)의 공통 실행을 사용한다.

