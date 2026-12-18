#!/usr/bin/env python3
"""G2 语音、音频、显示与灯带交互接口封装（Agibot GDK 4.2.7）。

涵盖能力：
- 语音播报：`play_tts()`、`play_audio()`、`stop_audio_play()`、`play_video()`
- 语音参数：`set_language()`、`set_volume()`、`set_wakeup_switch()`、`set_audio_switch()`、`set_display_switch()`
- 状态与识别：`get_func_status()`、`get_tts_status()`、`get_audio_state()`、`get_asr_text()`、`register_callback()`
- 机身灯带控制（GDK 4.2.7）：`init_led_strip_control()`、`set_led_strip()`、`release_led_strip_control()`
"""

from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import agibot_gdk

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2Interaction:
    """Agibot GDK 4.2.7 语音交互与机身灯带二次封装类。"""

    LANGUAGE_MAP: Dict[str, agibot_gdk.Language] = {
        "zh": agibot_gdk.Language.kLanguageChinese,
        "cn": agibot_gdk.Language.kLanguageChinese,
        "chinese": agibot_gdk.Language.kLanguageChinese,
        "en": agibot_gdk.Language.kLanguageEnglish,
        "english": agibot_gdk.Language.kLanguageEnglish,
    }

    LED_STRIP_MAP: Dict[str, agibot_gdk.LedStripId] = {
        "head": agibot_gdk.LedStripId.kHead,
        "back": agibot_gdk.LedStripId.kBack,
        "chest_left": agibot_gdk.LedStripId.kChestLeft,
        "chest_right": agibot_gdk.LedStripId.kChestRight,
        "chassis_front": agibot_gdk.LedStripId.kChassisFront,
        "chassis_left": agibot_gdk.LedStripId.kChassisLeft,
        "chassis_right": agibot_gdk.LedStripId.kChassisRight,
    }

    LED_MODE_MAP: Dict[str, agibot_gdk.LedStripMode] = {
        "hold": agibot_gdk.LedStripMode.kHold,
        "flash": agibot_gdk.LedStripMode.kFlash,
        "sine_breath": agibot_gdk.LedStripMode.kSineBreath,
        "triangle_breath": agibot_gdk.LedStripMode.kTriangleBreath,
        "sequence": agibot_gdk.LedStripMode.kSequence,
        "reverse_sequence": agibot_gdk.LedStripMode.kReverseSequence,
        "sync": agibot_gdk.LedStripMode.kSync,
    }

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._interaction: Optional[agibot_gdk.Interaction] = None
        self._led_inited = False
        self._is_closed = False

        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._interaction = agibot_gdk.Interaction()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._interaction is None:
            raise RuntimeError("G2Interaction 实例已关闭，请重新创建实例")

    # ===================== 1. 语音与媒体播放 =====================

    def play_tts(self, text: str) -> None:
        """播放文本转语音（TTS）。"""
        self._check_alive()
        self._interaction.play_tts(str(text))

    def play_audio(self, audio_path: str) -> None:
        """播放机器人端本地音频文件。"""
        self._check_alive()
        self._interaction.play_audio(str(audio_path))

    def stop_audio_play(self) -> None:
        """立即停止当前音频/TTS 播放。"""
        self._check_alive()
        self._interaction.stop_audio_play()

    def play_video(self, video_path: str, loop_count: int = 1) -> None:
        """在机器人屏幕播放视频文件。"""
        self._check_alive()
        self._interaction.play_video(str(video_path), int(loop_count))

    # ===================== 2. 语音系统设置与开关 =====================

    def set_language(self, language: str = "zh") -> None:
        """设置语音语言：`'zh'`/`'cn'`/`'chinese'` 或 `'en'`/`'english'`。"""
        self._check_alive()
        key = language.strip().lower()
        if key not in self.LANGUAGE_MAP:
            raise ValueError(f"不支持的语言 '{language}'，可选: {list(self.LANGUAGE_MAP.keys())}")
        self._interaction.set_language(self.LANGUAGE_MAP[key])

    def set_volume(self, volume: int) -> None:
        """设置音量（0 ~ 100）。"""
        self._check_alive()
        vol = int(volume)
        if not (0 <= vol <= 100):
            raise ValueError(f"音量范围 0~100，收到: {vol}")
        self._interaction.set_volume(vol)

    def set_wakeup_switch(self, is_on: bool) -> None:
        """开启或关闭语音唤醒。"""
        self._check_alive()
        self._interaction.set_wakeup_switch(bool(is_on))

    def set_audio_switch(self, is_on: bool) -> None:
        """开启或关闭音频输出。"""
        self._check_alive()
        self._interaction.set_audio_switch(bool(is_on))

    def set_display_switch(self, is_on: bool) -> None:
        """开启或关闭胸屏显示。"""
        self._check_alive()
        self._interaction.set_display_switch(bool(is_on))

    # ===================== 3. 状态查询与 ASR 回调 =====================

    def get_func_status(self) -> Dict[str, Any]:
        """获取语音交互功能状态字典。"""
        self._check_alive()
        st = self._interaction.get_func_status()
        return {
            "func_status": st.func_status,
            "wakeup_status": st.wakeup_status,
            "wakeup_enabled": bool(st.wakeup_enabled),
            "display_enabled": bool(st.display_enabled),
            "audio_enabled": bool(st.audio_enabled),
            "cn_volume": int(st.cn_settings.volume),
            "en_volume": int(st.en_settings.volume),
            "timestamp": int(st.timestamp),
        }

    def get_tts_status(self) -> Dict[str, Any]:
        """获取当前 TTS 播放状态。"""
        self._check_alive()
        st = self._interaction.get_tts_status()
        return {
            "status": st.status,
            "text": str(st.text),
            "domain": str(st.domain),
            "error_message": str(st.error_message),
        }

    def get_audio_state(self) -> Dict[str, Any]:
        """获取音频通道状态。"""
        self._check_alive()
        st = self._interaction.get_audio_state()
        return {"pkg_name": str(st.pkg_name), "state": st.state}

    def get_asr_text(self) -> str:
        """获取最新一次语音识别（ASR）文本。"""
        self._check_alive()
        return str(self._interaction.get_asr_text())

    def register_callback(self, event_type: str, callback: Callable) -> None:
        """注册交互事件回调（例如 `event_type='get_asr_text'`）。"""
        self._check_alive()
        self._interaction.register_callback(str(event_type), callback)

    def unregister_callback(self, event_type: str) -> None:
        """注销交互事件回调。"""
        self._check_alive()
        self._interaction.unregister_callback(str(event_type))

    # ===================== 4. 机身灯带控制（GDK 4.2.7） =====================

    def init_led_strip_control(self) -> int:
        """申请灯带控制权。"""
        self._check_alive()
        ret = int(self._interaction.init_led_strip_control())
        if ret == 0:
            self._led_inited = True
        return ret

    def set_led_strip(
        self,
        strips: Sequence[str] = ("head",),
        rgb: Tuple[int, int, int] = (0, 255, 0),
        mode: str = "hold",
        speed: int = 50,
    ) -> int:
        """设置一个或多个灯带颜色与灯效模式。

        参数:
            strips: 灯带名列表，可选 `head`/`back`/`chest_left`/`chest_right`/`chassis_front`/`chassis_left`/`chassis_right` 或 `'all'`。
            rgb: `(R, G, B)` 0~255。
            mode: `'hold'` / `'flash'` / `'sine_breath'` / `'triangle_breath'` / `'sequence'` / `'reverse_sequence'` / `'sync'`。
            speed: 动效速度。
        """
        self._check_alive()
        if not self._led_inited:
            self.init_led_strip_control()
        if mode not in self.LED_MODE_MAP:
            raise ValueError(f"不支持的灯效 mode='{mode}'，可选: {list(self.LED_MODE_MAP.keys())}")

        if isinstance(strips, str):
            strip_names = list(self.LED_STRIP_MAP.keys()) if strips == "all" else [strips]
        else:
            strip_names = list(strips)

        controls: List[agibot_gdk.LedStripControl] = []
        r, g, b = [int(v) for v in rgb]
        for name in strip_names:
            if name not in self.LED_STRIP_MAP:
                raise ValueError(f"不支持的灯带 '{name}'，可选: {list(self.LED_STRIP_MAP.keys())}")
            ctrl = agibot_gdk.LedStripControl()
            ctrl.strip_id = self.LED_STRIP_MAP[name]
            ctrl.mode = self.LED_MODE_MAP[mode]
            ctrl.red = r
            ctrl.green = g
            ctrl.blue = b
            ctrl.speed = int(speed)
            controls.append(ctrl)
        return int(self._interaction.set_led_strips(controls))

    def release_led_strip_control(self) -> int:
        """归还灯带控制权（恢复系统默认灯效）。"""
        self._check_alive()
        ret = int(self._interaction.release_led_strip_control())
        self._led_inited = False
        return ret

    # ===================== 5. 资源管理 =====================

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        if self._led_inited and self._interaction is not None:
            try:
                self._interaction.release_led_strip_control()
            except Exception:
                pass
            self._led_inited = False
        self._interaction = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2Interaction":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2Interaction() as inter:
        print("语音功能状态:", inter.get_func_status())
        print("TTS 状态:", inter.get_tts_status())
        print("音频状态:", inter.get_audio_state())
