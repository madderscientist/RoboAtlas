// 配音：优先播放节点的预录音频（按台词文本查表）；没有预录的台词（比如刚改过的）用浏览器朗读（Web Speech API）。
import type { BakedLine } from "./atlas";

const CHARS_PER_SECOND = 4.8;
const STORAGE_KEY = "roboatlas.voice";

/** 给朗读引擎的文本：把为了念清楚而拆开的缩写拼回去 */
export const spoken = (text: string) => text.replace(/O S C/g, "OSC").replace(/T C P/g, "TCP");

export class Voice {
  /** "auto"：有预录用预录，否则浏览器自动选声音；"browser:<名字>"：指定浏览器声音；"mute"：静音 */
  mode = localStorage.getItem(STORAGE_KEY) || "auto";
  readonly audio = new Audio();
  onchange: (() => void) | null = null;
  private baked = new Map<string, BakedLine>();
  private voices: SpeechSynthesisVoice[] = [];
  private utterance: SpeechSynthesisUtterance | null = null;

  constructor() {
    if (!("speechSynthesis" in window)) return;
    const load = () => {
      this.voices = speechSynthesis.getVoices().filter((v) => v.lang.toLowerCase().startsWith("zh"));
      this.onchange?.();
    };
    load();
    speechSynthesis.addEventListener("voiceschanged", load);
  }

  /** 切换到某个节点的预录配音 */
  useBaked(lines: Map<string, BakedLine>) {
    this.stop();
    this.baked = lines;
  }

  /** 下拉框选项：[value, label] */
  options(): [string, string][] {
    const opts: [string, string][] = [["auto", this.baked.size ? "预录配音（云扬）" : "浏览器朗读（自动选声音）"]];
    for (const v of this.voices) opts.push([`browser:${v.name}`, `浏览器朗读：${v.name}`]);
    opts.push(["mute", "静音（只看字幕）"]);
    return opts;
  }

  setMode(mode: string) {
    this.stop();
    this.mode = mode;
    localStorage.setItem(STORAGE_KEY, mode);
  }

  private bakedLine(text: string) {
    return this.mode === "auto" ? this.baked.get(text) : undefined;
  }

  private browserVoice() {
    if (this.mode.startsWith("browser:")) return this.voices.find((v) => `browser:${v.name}` === this.mode);
    // 预录缺失时的兜底：优先 Edge 的在线自然语音
    return this.voices.find((v) => /Yunyang|Yunxi/.test(v.name)) || this.voices.find((v) => /Natural|Online/.test(v.name))
      || this.voices.find((v) => v.lang === "zh-CN") || this.voices[0];
  }

  /** 这句台词在 1× 速度下大约念多久（秒） */
  duration(text: string): number {
    if (this.mode === "mute") return 0;
    return this.bakedLine(text)?.duration ?? text.length / CHARS_PER_SECOND;
  }

  /** offset：从这句的第几秒开始（只有预录音频能从中间开始） */
  speak(text: string, rate: number, offset = 0) {
    this.stop();
    if (this.mode === "mute") return;
    const baked = this.bakedLine(text);
    if (baked) {
      this.audio.src = baked.url;
      this.audio.playbackRate = rate;
      this.audio.currentTime = offset;
      this.audio.play().catch(() => {});
      return;
    }
    if (offset > 0.3 || !("speechSynthesis" in window)) return;
    const voice = this.browserVoice();
    // 按句切开：Chrome 的在线语音念长句会在 15 s 左右被截断
    const sentences = spoken(text).split(/(?<=[。！？；])/).filter((s) => s.trim());
    const queue = sentences.map((sentence) => {
      const u = new SpeechSynthesisUtterance(sentence);
      if (voice) u.voice = voice;
      u.lang = voice?.lang || "zh-CN";
      u.rate = rate;
      return u;
    });
    const last = queue.at(-1);
    if (!last) return;
    last.onend = () => { if (this.utterance === last) this.utterance = null; };
    this.utterance = last;
    for (const u of queue) speechSynthesis.speak(u);
  }

  speaking(): boolean {
    return (!this.audio.paused && !this.audio.ended) || this.utterance !== null;
  }

  pause() {
    this.audio.pause();
    if (this.utterance) speechSynthesis.pause();
  }

  /** 返回是否有可继续的朗读 */
  resume(rate: number): boolean {
    if (this.utterance) {
      speechSynthesis.resume();
      return true;
    }
    if (this.audio.src && this.audio.currentTime > 0 && !this.audio.ended) {
      this.audio.playbackRate = rate;
      this.audio.play().catch(() => {});
      return true;
    }
    return false;
  }

  setRate(rate: number) {
    if (!this.audio.paused) this.audio.playbackRate = rate;
  }

  stop() {
    this.audio.pause();
    this.audio.removeAttribute("src");
    if (this.utterance) {
      this.utterance = null;
      speechSynthesis.cancel();
    }
  }
}
