"""Offline, one utterance per request. Recognized text is never executed on the server."""

import io
import json
import wave
from pathlib import Path
from threading import Lock

# The spaces separate words in the small Mandarin model's lexicon.
PHRASES = (
    "播放 回放",
    "开始 播放",
    "继续 播放",
    "暂停 播放",
    "暂停 回放",
    "暂停",
    "播放",
    "打开 起步 诊断",
    "起步 诊断",
    "打开 接入 检查",
    "接入 检查",
    "返回 指挥 台",
    "任务 指挥 台",
    "返回 三维",
    "三维 模型",
    "全局 视角",
    "左 腕 视角",
    "右 腕 视角",
    "左 手 视角",
    "右 手 视角",
    "左 相机",
    "右 相机",
    "显示 轨迹",
    "隐藏 轨迹",
    "俯视",
    "正面",
    "视角 复位",
    "报告 状态",
    "上 一个 事件",
    "下一个 事件",
    "汇报 状态",
    "查询 状态",
    "当前 状态",
    "语音 帮助",
    "停止 播放",
)


class Speech:
    def __init__(self, folder: Path):
        self.folder = folder
        self.asr = self.tts = None
        self.lock = Lock()

    def load(self):
        asr = self.folder / "vosk-model-small-cn-0.22"
        tts = self.folder / "zh_CN-huayan-medium.onnx"
        if asr.is_dir():
            try:
                import vosk

                vosk.SetLogLevel(-1)
                self.asr = vosk.Model(str(asr))
            except Exception as exc:
                print(f"Local recognition unavailable ({type(exc).__name__})")
        if tts.is_file():
            try:
                from piper_tts import PiperVoice

                self.tts = PiperVoice.load(tts)
            except Exception as exc:
                print(f"Local speech unavailable ({type(exc).__name__})")

    def recognize(self, pcm: bytes):
        from vosk import KaldiRecognizer

        if not 3200 <= len(pcm) <= 192000 or len(pcm) % 2:
            raise ValueError("Expected 0.1-6 s of PCM16 at 16 kHz")
        with self.lock:
            grammar = json.dumps([*PHRASES, "[unk]"], ensure_ascii=False)
            rec = KaldiRecognizer(self.asr, 16000, grammar)
            rec.SetWords(True)
            rec.AcceptWaveform(pcm)
            result = json.loads(rec.FinalResult())
            if not result.get("result") or any(word["conf"] < 0.65 for word in result["result"]):
                return ""
            text = result["text"].replace(" ", "")
            return text if text in {p.replace(" ", "") for p in PHRASES} else ""

    def synthesize(self, text):
        if not isinstance(text, str) or not 1 <= len(text) <= 160:
            raise ValueError("Invalid speech length")
        data = io.BytesIO()
        with self.lock, wave.open(data, "wb") as out:
            self.tts.synthesize_wav(text, out)
        return data.getvalue()
