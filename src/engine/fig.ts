// 立即模式绘图：图形画在 canvas 上，文字/公式（KaTeX）画在叠加的 DOM 层上。
// 坐标约定与 matplotlib 相同：图坐标 (0,0) 左下、(1,1) 右上；字号、线宽单位为 pt（画面 12.8×7.2 in）。
import katex from "katex";
import { notation } from "./notation";

const W = 1280, H = 720;
export const PT = H / (7.2 * 72);

/** "k"、"#rrggbb" 或 [r, g, b]（0..1） */
export type Color = string | readonly number[];
export type Vec = number[];
export type LineStyle = "-" | "--" | ":" | "-.";
type HAlign = "left" | "center" | "right";
type VAlign = "top" | "center" | "bottom" | "baseline";

export interface BoxOpts { fc?: Color; ec?: Color; lw?: number; pad?: number }
export interface TextOpts {
  size?: number; color?: Color; alpha?: number; ha?: HAlign; va?: VAlign; weight?: "bold"; box?: BoxOpts; linespacing?: number;
}
export interface Brace { i: number; label: string; color: Color; alpha?: number; drop?: number; size?: number }
export interface EqOpts { size?: number; alpha?: number; braces?: Brace[] }
export interface StrokeOpts { color?: Color; lw?: number; alpha?: number; ls?: LineStyle; cap?: CanvasLineCap }
export interface ShapeOpts { fc?: Color | null; ec?: Color; lw?: number; alpha?: number; ls?: LineStyle }
export interface RectOpts extends ShapeOpts { fill?: boolean; hatch?: boolean }
export interface ArrowOpts { lw?: number; ms?: number; alpha?: number; ls?: LineStyle }
export interface DotOpts { color?: Color; ms?: number; alpha?: number }

type TextItem = TextOpts & { kind: "t"; x: number; y: number; s: string };
type EqItem = EqOpts & { kind: "eq"; x: number; y: number; pieces: [string, Color][]; va: VAlign };

const DASH: Record<string, number[]> = { "--": [3.7, 1.6], ":": [1, 1.65], "-.": [6.4, 1.6, 1, 1.6] };
const SHIFT_X: Record<HAlign, string> = { left: "0", center: "-50%", right: "-100%" };
const SHIFT_Y: Record<VAlign, string> = { top: "0", center: "-50%", bottom: "-100%", baseline: "-80%" };
const richCache = new Map<string, string>();

export function css(color: Color): string {
  if (typeof color !== "string") return `rgb(${color.map((c) => Math.round(c * 255)).join(",")})`;
  return color === "k" ? "#000" : color;
}

const ESCAPES: Record<string, string> = { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" };
const escapeHtml = (s: string) => s.replace(/[&<>"]/g, (c) => ESCAPES[c]);

/** "文字 $公式$" → HTML（公式用 KaTeX），结果缓存 */
export function rich(s: string): string {
  let html = richCache.get(s);
  if (html !== undefined) return html;
  html = s.split(/(\$[^$]*\$)/).map((part) => {
    if (part.length > 1 && part.startsWith("$") && part.endsWith("$")) {
      return katex.renderToString(notation(part.slice(1, -1)), { throwOnError: false, output: "html" });
    }
    return part.split("\n").map((line) => `<span class="tx">${escapeHtml(line)}</span>`).join("<br>");
  }).join("");
  richCache.set(s, html);
  return html;
}

function eqHtml(it: EqItem): string {
  const braces = new Map((it.braces ?? []).map((b) => [b.i, b]));
  return `<span class="eq">${it.pieces.map(([s, color], i) => {
    const b = braces.get(i);
    const brace = b ? `<span class="brace" style="color:${css(b.color)};--drop:${b.drop ?? 0.035}">` +
      `<span class="brace-line"></span><span class="brace-stem"></span>` +
      `<span class="brace-label" style="font-size:${(b.size ?? 14) / (it.size ?? 24)}em">${rich(b.label)}</span></span>` : "";
    return `<span class="piece" style="color:${css(color)}">${rich(s)}${brace}</span>`;
  }).join("")}</span>`;
}

const itemKey = (it: TextItem | EqItem) => it.kind === "eq"
  ? "eq|" + it.pieces.map((p) => p[0] + p[1]).join("|") + "|" + (it.braces ?? []).map((b) => b.i + b.label + b.color + (b.drop ?? 0.035)).join("|")
  : "t|" + it.s;

export class Fig {
  readonly W = W;
  readonly H = H;
  readonly ctx: CanvasRenderingContext2D;
  readonly full: Panel;
  private scale = 1;
  private dpr = 1;
  private items: (TextItem | EqItem)[] = [];
  /** 叠加层的 DOM 元素按顺序复用；keys 记录每个元素当前显示的内容 */
  private pool: HTMLDivElement[] = [];
  private keys: string[] = [];

  constructor(private canvas: HTMLCanvasElement, private overlay: HTMLElement) {
    this.ctx = canvas.getContext("2d")!;
    this.full = new Panel(this, [0, 0, 1, 1], [0, 1], [0, 1], false);
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.scale = rect.width / W;
    this.canvas.width = Math.round(rect.width * this.dpr);
    this.canvas.height = Math.round(rect.height * this.dpr);
    this.overlay.style.setProperty("--u", String(this.scale));
  }

  begin() {
    const ctx = this.ctx;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = "#fff";
    ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
    const k = this.scale * this.dpr;
    ctx.setTransform(k, 0, 0, k, 0, 0);
    this.items = [];
  }

  /** rect = [左, 下, 宽, 高]（图坐标），xlim/ylim 为数据范围 */
  panel(rect: Vec, xlim: Vec, ylim: Vec, equal = true): Panel {
    return new Panel(this, rect, xlim, ylim, equal);
  }

  text(x: number, y: number, s: string, opts: TextOpts = {}) {
    if ((opts.alpha ?? 1) <= 0 || s === "") return;
    this.items.push({ ...opts, kind: "t", x, y, s });
  }

  /** 从左到右拼接彩色公式片段，可在某些片段下面加大括号和说明 */
  eq(x: number, y: number, pieces: [string, Color][], opts: EqOpts = {}) {
    if ((opts.alpha ?? 1) <= 0) return;
    this.items.push({ va: "center", ...opts, kind: "eq", x, y, pieces });
  }

  end() {
    const items = this.items;
    items.forEach((it, n) => {
      let el = this.pool[n];
      if (!el) {
        el = document.createElement("div");
        el.className = "t";
        this.overlay.appendChild(el);
        this.pool.push(el);
        this.keys.push("");
      }
      const key = itemKey(it);
      if (this.keys[n] !== key) {
        el.innerHTML = it.kind === "eq" ? eqHtml(it) : rich(it.s);
        this.keys[n] = key;
      }
      const st = el.style;
      st.display = "";
      st.left = (it.x * 100).toFixed(3) + "%";
      st.top = ((1 - it.y) * 100).toFixed(3) + "%";
      st.fontSize = `calc(${((it.size ?? 12) * PT).toFixed(2)}px * var(--u))`;
      st.opacity = String(it.alpha ?? 1);
      if (it.kind === "eq") {
        st.color = st.fontWeight = st.background = st.border = st.padding = st.borderRadius = st.lineHeight = "";
        st.textAlign = "left";
        st.transform = `translate(0, ${SHIFT_Y[it.va]})`;
        el.querySelectorAll<HTMLElement>(".brace").forEach((b, k) => { b.style.opacity = String(it.braces?.[k]?.alpha ?? 1); });
        return;
      }
      const box = it.box;
      st.color = css(it.color ?? "#000");
      st.fontWeight = it.weight === "bold" ? "700" : "";
      st.transform = `translate(${SHIFT_X[it.ha ?? "left"]}, ${SHIFT_Y[it.va ?? "baseline"]})`;
      st.textAlign = it.ha ?? "left";
      // matplotlib 的 linespacing 是行距；两行文字的总高约为 (linespacing + 1) 个字号
      st.lineHeight = it.linespacing ? String(it.linespacing - 0.25) : box ? "1" : "";
      st.background = box ? css(box.fc ?? "#fff") : "";
      st.border = box ? `calc(${((box.lw ?? 1) * PT).toFixed(2)}px * var(--u)) solid ${css(box.ec ?? "#000")}` : "";
      st.padding = box ? `${box.pad ?? 0.4}em` : "";
      st.borderRadius = box ? `${(box.pad ?? 0.4) * 0.8}em` : "";
    });
    for (let n = items.length; n < this.pool.length; n++) this.pool[n].style.display = "none";
  }
}

export class Panel {
  private readonly ctx: CanvasRenderingContext2D;
  private readonly sx: number;
  private readonly sy: number;
  private readonly left: number;
  private readonly top: number;
  /** 像 matplotlib 的 axes 一样把图形裁剪在框内（像素坐标 [x, y, w, h]）；null 表示不裁剪 */
  private readonly clip: [number, number, number, number] | null;

  /** equal = true 时等比例并在 rect 内居中（同 adjustable="box"） */
  constructor(private fig: Fig, rect: Vec, private xlim: Vec, private ylim: Vec, equal = true) {
    this.ctx = fig.ctx;
    const [rx, ry, rw, rh] = rect;
    const pw = rw * W, ph = rh * H, dx = xlim[1] - xlim[0], dy = ylim[1] - ylim[0];
    if (equal) {
      const s = Math.min(pw / dx, ph / dy);
      this.sx = this.sy = s;
      this.left = rx * W + (pw - dx * s) / 2;
      this.top = (1 - ry - rh) * H + (ph - dy * s) / 2;
      this.clip = [this.left, this.top, dx * s, dy * s];
    } else {
      this.sx = pw / dx;
      this.sy = ph / dy;
      this.left = rx * W;
      this.top = (1 - ry - rh) * H;
      this.clip = null;
    }
  }

  private clipped(draw: () => void) {
    if (!this.clip) return draw();
    this.ctx.save();
    this.ctx.beginPath();
    this.ctx.rect(...this.clip);
    this.ctx.clip();
    draw();
    this.ctx.restore();
  }

  /** 数据坐标 → 画布像素（1280×720 逻辑像素） */
  px(p: Vec): Vec {
    return [this.left + (p[0] - this.xlim[0]) * this.sx, this.top + (this.ylim[1] - p[1]) * this.sy];
  }

  /** 数据坐标 → 图坐标 */
  toFig(p: Vec): Vec {
    const [X, Y] = this.px(p);
    return [X / W, 1 - Y / H];
  }

  private stroke(o: StrokeOpts) {
    const ctx = this.ctx;
    const lw = (o.lw ?? 1.5) * PT;
    ctx.lineWidth = lw;
    ctx.strokeStyle = css(o.color ?? "#000");
    ctx.globalAlpha = o.alpha ?? 1;
    ctx.lineCap = o.cap ?? "butt";
    ctx.lineJoin = "round";
    ctx.setLineDash(o.ls && DASH[o.ls] ? DASH[o.ls].map((v) => v * lw) : []);
  }

  private fillStroke(o: ShapeOpts) {
    const ctx = this.ctx;
    ctx.globalAlpha = o.alpha ?? 1;
    if (o.fc && o.fc !== "none") {
      ctx.fillStyle = css(o.fc);
      ctx.fill();
    }
    if (o.ec) {
      const lw = (o.lw ?? 1) * PT;
      ctx.lineWidth = lw;
      ctx.strokeStyle = css(o.ec);
      ctx.setLineDash(o.ls && DASH[o.ls] ? DASH[o.ls].map((v) => v * lw) : []);
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }

  private path(points: Vec[]) {
    this.ctx.beginPath();
    points.forEach((p, k) => {
      const [X, Y] = this.px(p);
      if (k) this.ctx.lineTo(X, Y);
      else this.ctx.moveTo(X, Y);
    });
  }

  line(points: Vec[], o: StrokeOpts = {}) {
    if ((o.alpha ?? 1) <= 0 || points.length < 2) return;
    this.clipped(() => {
      this.stroke(o);
      this.path(points);
      this.ctx.stroke();
      this.ctx.globalAlpha = 1;
    });
  }

  circle(center: Vec, r: number, o: ShapeOpts = {}) {
    if ((o.alpha ?? 1) <= 0) return;
    this.clipped(() => {
      const [X, Y] = this.px(center);
      this.ctx.beginPath();
      this.ctx.arc(X, Y, r * this.sx, 0, 2 * Math.PI);
      this.fillStroke(o);
    });
  }

  /** 屏幕尺寸固定的圆点（ms 单位 pt，同 plot(..., "o")） */
  dot(p: Vec, o: DotOpts = {}) {
    if ((o.alpha ?? 1) <= 0) return;
    this.clipped(() => {
      const [X, Y] = this.px(p);
      this.ctx.beginPath();
      this.ctx.arc(X, Y, ((o.ms ?? 6) * PT) / 2, 0, 2 * Math.PI);
      this.fillStroke({ fc: o.color ?? "#000", alpha: o.alpha });
    });
  }

  polygon(points: Vec[], o: ShapeOpts = {}) {
    if ((o.alpha ?? 1) <= 0) return;
    this.clipped(() => {
      this.path(points);
      this.ctx.closePath();
      this.ctx.setLineDash([]);
      this.fillStroke(o);
    });
  }

  rect(x: number, y: number, w: number, h: number, o: RectOpts = {}) {
    this.polygon([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], { ...o, fc: o.fill === false ? null : o.fc });
    if (!o.hatch) return;
    this.clipped(() => {
      const ctx = this.ctx;
      const [X0, Y1] = this.px([x, y]), [X1, Y0] = this.px([x + w, y + h]);
      ctx.save();
      ctx.beginPath();
      ctx.rect(X0, Y0, X1 - X0, Y1 - Y0);
      ctx.clip();
      ctx.strokeStyle = css(o.ec ?? "#000");
      ctx.lineWidth = PT;
      ctx.setLineDash([]);
      ctx.beginPath();
      for (let s = -(Y1 - Y0); s < X1 - X0; s += 7) {
        ctx.moveTo(X0 + s, Y1);
        ctx.lineTo(X0 + s + (Y1 - Y0), Y0);
      }
      ctx.stroke();
      ctx.restore();
    });
  }

  /** 椭圆弧，角度单位度，从 th1 逆时针到 th2（同 matplotlib Arc） */
  arc(center: Vec, w: number, h: number, th1: number, th2: number, o: StrokeOpts = {}) {
    if ((o.alpha ?? 1) <= 0) return;
    this.clipped(() => {
      const [X, Y] = this.px(center);
      this.stroke(o);
      this.ctx.beginPath();
      this.ctx.ellipse(X, Y, (w / 2) * this.sx, (h / 2) * this.sy, 0, (-th1 * Math.PI) / 180, (-th2 * Math.PI) / 180, true);
      this.ctx.stroke();
      this.ctx.globalAlpha = 1;
    });
  }

  /** 在像素坐标 tip 处画实心三角箭头，返回箭杆应停的位置 */
  private head(tip: Vec, from: Vec, color: Color, ms: number, alpha: number): Vec {
    const ctx = this.ctx;
    const [X, Y] = tip;
    let dx = X - from[0], dy = Y - from[1];
    const n = Math.hypot(dx, dy) || 1;
    dx /= n;
    dy /= n;
    const len = 0.4 * ms * PT, half = 0.2 * ms * PT;
    ctx.globalAlpha = alpha;
    ctx.fillStyle = css(color);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(X, Y);
    ctx.lineTo(X - dx * len - dy * half, Y - dy * len + dx * half);
    ctx.lineTo(X - dx * len + dy * half, Y - dy * len - dx * half);
    ctx.closePath();
    ctx.fill();
    ctx.globalAlpha = 1;
    return [X - dx * len * 0.8, Y - dy * len * 0.8];
  }

  /** 实心三角箭头（同 FancyArrowPatch "-|>"），vec 为数据坐标里的箭头向量 */
  arrow(start: Vec, vec: Vec, color: Color, o: ArrowOpts = {}) {
    const alpha = o.alpha ?? 1;
    if (alpha <= 0 || Math.hypot(vec[0], vec[1]) < 1e-9) return;
    this.clipped(() => {
      const a = this.px(start), b = this.px([start[0] + vec[0], start[1] + vec[1]]);
      const base = this.head(b, a, color, o.ms ?? 20, alpha);
      this.stroke({ color, lw: o.lw ?? 3, alpha, ls: o.ls });
      this.ctx.beginPath();
      this.ctx.moveTo(a[0], a[1]);
      this.ctx.lineTo(base[0], base[1]);
      this.ctx.stroke();
      this.ctx.globalAlpha = 1;
    });
  }

  /** 两端箭头（同 annotate arrowstyle="<->"） */
  dblArrow(p0: Vec, p1: Vec, color: Color, o: ArrowOpts = {}) {
    const alpha = o.alpha ?? 1;
    if (alpha <= 0) return;
    this.clipped(() => {
      const ctx = this.ctx;
      const a = this.px(p0), b = this.px(p1);
      this.stroke({ color, lw: o.lw ?? 1.5, alpha });
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();
      const ms = o.ms ?? 10, len = 0.4 * ms * PT, half = 0.2 * ms * PT;
      for (const [tip, from] of [[a, b], [b, a]]) {
        let dx = tip[0] - from[0], dy = tip[1] - from[1];
        const n = Math.hypot(dx, dy) || 1;
        dx /= n;
        dy /= n;
        ctx.beginPath();
        ctx.moveTo(tip[0] - dx * len - dy * half, tip[1] - dy * len + dx * half);
        ctx.lineTo(tip[0], tip[1]);
        ctx.lineTo(tip[0] - dx * len + dy * half, tip[1] - dy * len - dx * half);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
    });
  }

  /** 弯箭头（同 connectionstyle="arc3,rad=..."） */
  curvedArrow(p0: Vec, p1: Vec, rad: number, color: Color, o: ArrowOpts = {}) {
    const alpha = o.alpha ?? 1;
    if (alpha <= 0) return;
    this.clipped(() => {
      const mid = [(p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2];
      const d = [p1[0] - p0[0], p1[1] - p0[1]];
      const c = this.px([mid[0] + rad * d[1], mid[1] - rad * d[0]]);
      const a = this.px(p0), b = this.px(p1);
      const base = this.head(b, c, color, o.ms ?? 18, alpha);
      this.stroke({ color, lw: o.lw ?? 2.5, alpha });
      this.ctx.beginPath();
      this.ctx.moveTo(a[0], a[1]);
      this.ctx.quadraticCurveTo(c[0], c[1], base[0], base[1]);
      this.ctx.stroke();
      this.ctx.globalAlpha = 1;
    });
  }

  /** 文字锚在数据坐标上（不裁剪） */
  text(x: number, y: number, s: string, opts: TextOpts = {}) {
    const [fx, fy] = this.toFig([x, y]);
    this.fig.text(fx, fy, s, opts);
  }
}
