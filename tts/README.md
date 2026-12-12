# The narrator

A local neural Chinese voice. Nothing is sent anywhere: the model runs on the CPU
through ONNX Runtime, and there is no network call anywhere in this directory.

## The model

- **Kokoro v1.1, Mandarin** (`kokoro-multi-lang-v1_1`) - 82 million parameters,
  Apache-2.0. Downloaded from the sherpa-onnx release of the same name.
- **Runtime**: sherpa-onnx 2.0.3 (Apache-2.0), which pulls in onnxruntime.
- **Determinism**: `model.det.onnx` is a copy of the model with the random-noise input
  replaced by a fixed one, so the same text always gives the same waveform.

    https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/kokoro-multi-lang-v1_1.tar.bz2

The reference implementation and the model card are at hexgrad/Kokoro-82M-v1.1-zh.

## How the voice was chosen

Nobody working on this film can listen to the output, so the choice was made by
measurement, in `eval.py`:

1. every Mandarin speaker of the model (100 of them) reads the same sentence;
2. an independent speech recogniser (Paraformer) transcribes it;
3. the transcription is compared with the text **syllable by syllable, with tones**.
   Comparing characters would be wrong: the recogniser cannot tell 成形 from 成型,
   and that is its problem, not the speaker's. Tones matter, so they are kept;
4. the shortlist is scored for audio quality (DNSMOS, a no-reference model),
   pitch stability and pace;
5. the winner is `zf_040`: syllable error rate 1.9 % over sixteen lines,
   DNSMOS 3.96, a mean pitch of 208 Hz, 3.6 characters a second.

    python eval.py screen       every speaker, one sentence      (~25 min)
    python eval.py shortlist 10  the best ten, sixteen lines each (~12 min)
    python eval.py ab           one sample per candidate, for a human to compare

`screen_kokoro.json` and `shortlist.json` hold the results of the run that chose the
voice; `screen_fanchenC.json` is the same measurement for a second model (VITS
fanchen-C), which scored lower.

## A note on Latin names

The Chinese lexicon has no entry for RRT, MINCO or MPC: the model drops them
silently (`OOV word skipped: 'RRT'`) and pronounces a gap. The narration therefore
names these things in Chinese ("随机树", "最小控制代价法") and the pictures and the
captions carry the abbreviations. Adding the words to the lexicon with English
phonemes was tried and rejected - the Chinese model pronounces them unclearly
("RRT" came back as "average", MINCO as "minkle").

## Files

    common.py     the measurement code: levels, edit distance, pitch, resampling
    engines.py    the TTS backends (Kokoro, VITS, and Piper as a baseline)
    screen.py     the speaker screen
    eval.py       the full evaluation and the choice of the voice
    fix_seed.py   makes the deterministic copy of the model
    download.py   fetches the models

The models themselves (`models/`) and the runtime (`libs/`) are not in the repository;
`download.py` fetches them.
