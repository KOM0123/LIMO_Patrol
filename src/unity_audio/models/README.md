# 2026-09-08 한국어 TTS 음성 모델 (Piper, KSS)

출처: [rhasspy/piper-voices](https://huggingface.co/rhasspy/piper-voices),
`ko/ko_KR/kss/medium/` — 라이선스는 저장소 자체 조건을 따른다(모델은
공개 KSS 데이터셋 기반, 단일 화자, 여성 음성).

`neurlang/piper-onnx-kss-korean`(같은 KSS 데이터셋 기반이지만
`phoneme_type: pygoruut`)은 **호환 안 됨** — 설치한 `piper-tts`
pip 패키지(1.8.0)는 `pygoruut` phoneme type을 모른다. 이 폴더의
`ko_KR-kss-medium.onnx`는 `phoneme_type: espeak`라서 표준 `piper` CLI로
바로 동작한다(2026-09-08 LIMO에서 재생 확인).

사용법: `unity_audio_notifier`의 `tts_model_path` 파라미터가 이
`.onnx` 파일을 가리키면 된다(`.onnx.json`은 같은 폴더에 있어야 함).

```bash
echo '텍스트' | piper --model ko_KR-kss-medium.onnx --output_file out.wav
```

LIMO에는 `pip3 install --user piper-tts`로 설치했다. **주의**:
`piper-tts`가 pip numpy 2.x를 끌어와 `cv_bridge`를 깨뜨렸던 적이
있다(2026-09-08) — numpy는 반드시 시스템 apt 버전(1.21.5)을 유지하고,
`pip3 install piper-tts`만 하고 numpy는 별도로 건드리지 말 것. 이미
설치돼 있다면 `pip3 list --user | grep numpy`로 확인 후 2.x면
`pip3 uninstall numpy`로 시스템 버전으로 되돌린다.
