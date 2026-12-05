// 一个节点 = 若干场景顺序播放。每个场景有自己的“画面时间”，台词在提示点开始念；
// 台词念不完时，这一段画面会放慢（time warp），浏览器朗读比预估慢时画面会停下来等。
import type { Fig } from "@/engine/fig";
import type { AtlasNode, Scene, SceneModule } from "./atlas";
import type { Voice } from "./voice";

const GAP = 0.35;

function interp(x: number, xs: number[], ys: number[]): number {
  if (x <= xs[0]) return ys[0];
  for (let k = 1; k < xs.length; k++) {
    if (x <= xs[k]) return ys[k - 1] + ((ys[k] - ys[k - 1]) * (x - xs[k - 1])) / (xs[k] - xs[k - 1]);
  }
  return ys[ys.length - 1];
}

export interface Part {
  id: string;
  name?: string;
  fn: Scene;
  T: number;
  /** 画面时间与播放时间的对应折线 */
  visual: number[];
  real: number[];
  /** 在整个节点时间轴上的起点和长度（秒） */
  offset: number;
  length: number;
}

export interface Segment {
  text: string;
  dur: number;
  part: Part;
  start: number;
  end: number;
}

export interface PlayerUI {
  setup(player: Player): void;
  state(player: Player): void;
  update(player: Player, part: Part): void;
}

export class Player {
  node: AtlasNode | null = null;
  scenes: SceneModule = {};
  parts: Part[] = [];
  segs: Segment[] = [];
  playing = false;
  finished = false;
  speed = 1;
  time = 0;
  total = 0;
  current = -1;
  dirty = true;
  private nextSeg = 0;
  private last = 0;

  constructor(private fig: Fig, private voice: Voice, private ui: PlayerUI) {
    requestAnimationFrame((now) => this.tick(now));
  }

  load(node: AtlasNode, scenes: SceneModule) {
    this.voice.stop();
    this.node = node;
    this.scenes = scenes;
    this.parts = [];
    this.segs = [];
    let offset = 0;
    for (const { id, name, duration: T, narration } of node.scenes) {
      const lines = narration.map(({ at, text }) => ({ at, text, dur: this.voice.duration(text) }));
      const visual = [0], real = [0];
      lines.forEach((line, k) => {
        if (line.at > visual[visual.length - 1]) {
          real.push(real[real.length - 1] + line.at - visual[visual.length - 1]);
          visual.push(line.at);
        }
        const end = k + 1 < lines.length ? lines[k + 1].at : T;
        real.push(real[real.length - 1] + Math.max(end - line.at, line.dur ? line.dur + GAP : 0));
        visual.push(end);
      });
      if (visual[visual.length - 1] < T) {
        real.push(real[real.length - 1] + T - visual[visual.length - 1]);
        visual.push(T);
      }
      const part: Part = { id, name, fn: scenes[id], T, visual, real, offset, length: real[real.length - 1] };
      for (const line of lines) this.segs.push({ text: line.text, dur: line.dur, part, start: offset + interp(line.at, visual, real), end: 0 });
      this.parts.push(part);
      offset += part.length;
    }
    this.segs.forEach((s, k) => {
      const next = this.segs[k + 1];
      s.end = next && next.part === s.part ? next.start : s.part.offset + s.part.length;
    });
    this.total = offset;
    this.finished = false;
    this.ui.setup(this);
    this.seek(0);
  }

  partAt(time: number): Part {
    return this.parts.findLast((p) => p.offset <= time) ?? this.parts[0];
  }

  seek(time: number) {
    this.time = Math.min(Math.max(time, 0), this.total);
    this.voice.stop();
    const next = this.segs.findIndex((s) => s.start > this.time + 1e-6);
    this.nextSeg = next < 0 ? this.segs.length : next;
    this.current = this.nextSeg - 1;
    this.finished = false;
    if (this.playing) this.voiceAtTime();
    this.dirty = true;
  }

  private voiceAtTime() {
    const s = this.segs[this.current];
    if (s && this.time - s.start < s.dur) this.voice.speak(s.text, this.speed, this.time - s.start);
  }

  play() {
    if (this.finished || this.time >= this.total) this.seek(0);
    this.playing = true;
    if (!this.voice.resume(this.speed)) this.voiceAtTime();
    this.ui.state(this);
  }

  pause() {
    this.playing = false;
    this.voice.pause();
    this.ui.state(this);
  }

  toggle() {
    if (this.playing) this.pause();
    else this.play();
  }

  /** 跳到上一句 / 下一句 */
  step(direction: 1 | -1) {
    const cur = this.segs[this.current];
    let target: number;
    if (direction > 0) target = this.segs[this.current + 1]?.start ?? this.total;
    else if (cur && this.time - cur.start > 1.5) target = cur.start;
    else target = this.segs[Math.max(this.current - 1, 0)]?.start ?? 0;
    this.seek(target);
    if (!this.playing) this.play();
  }

  setSpeed(speed: number) {
    this.speed = speed;
    this.voice.setRate(speed);
  }

  private tick(now: number) {
    const dt = this.last ? Math.min(0.1, (now - this.last) / 1000) : 0;
    this.last = now;
    if (this.playing && this.parts.length) {
      let t = this.time + dt * this.speed;
      const cur = this.segs[this.current];
      if (cur && t > cur.end && this.voice.speaking()) t = Math.max(this.time, cur.end - 1e-6);
      while (this.nextSeg < this.segs.length && this.segs[this.nextSeg].start <= t) {
        const s = this.segs[this.nextSeg];
        this.current = this.nextSeg++;
        this.voice.speak(s.text, this.speed, Math.max(0, t - s.start));
      }
      this.time = Math.min(t, this.total);
      if (this.time >= this.total && !this.voice.speaking()) {
        this.playing = false;
        this.finished = true;
        this.ui.state(this);
      }
      this.dirty = true;
    }
    if (this.dirty && this.parts.length) {
      this.render();
      this.dirty = false;
    }
    requestAnimationFrame((n) => this.tick(n));
  }

  private render() {
    const part = this.partAt(this.time);
    const t = interp(this.time - part.offset, part.real, part.visual);
    this.fig.begin();
    part.fn(this.fig, t, part.T, this.node!.title);
    this.fig.end();
    this.ui.update(this, part);
  }
}
