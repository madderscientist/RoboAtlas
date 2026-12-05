// 入口：概念图页（#/）与节点页（#/node/<id>）
import "katex/dist/katex.min.css";
import "./style.css";
import { Atlas, type AtlasNode } from "./app/atlas";
import { GraphView } from "./app/graph";
import { Player, type PlayerUI } from "./app/player";
import { spoken, Voice } from "./app/voice";
import { Fig } from "./engine/fig";

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;

const VISITED_KEY = "roboatlas.visited";
const visited = new Set<string>(JSON.parse(localStorage.getItem(VISITED_KEY) || "[]"));
function markVisited(id: string) {
  visited.add(id);
  localStorage.setItem(VISITED_KEY, JSON.stringify([...visited]));
}

const clock = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
const link = (n: AtlasNode) => `<a href="#/node/${n.id}">${n.title}</a>`;

const atlas = new Atlas();
const graph = new GraphView($("graph"), $("path-list"), atlas);

// ---------- 节点页 ----------
const fig = new Fig($<HTMLCanvasElement>("canvas"), $("overlay"));
const voice = new Voice();
const scrub = $<HTMLInputElement>("scrub");
let scrubbing = false;

const ui: PlayerUI = {
  setup(player) {
    const node = player.node!;
    $("node-title").textContent = node.title;
    const deps = node.requires.map((d) => link(atlas.get(d)!)).join("·");
    const next = atlas.next(node.id).map(link).join("·");
    $("node-links").innerHTML = (deps ? `前置：${deps}` : "") + (next ? `　后续：${next}` : "");
    $("marks").innerHTML = player.parts.slice(1).map((p) => `<span style="left:${(100 * p.offset) / player.total}%"></span>`).join("");
    $("parts").innerHTML = player.parts.length > 1
      ? player.parts.map((p, k) => `<button data-k="${k}">${k + 1}. ${p.name ?? p.id}</button>`).join("")
      : "";
    $("parts").querySelectorAll<HTMLButtonElement>("button").forEach((b) => {
      b.onclick = () => player.seek(player.parts[Number(b.dataset.k)].offset);
    });
    this.state(player);
  },
  state(player) {
    $("play").textContent = player.playing ? "❚❚" : "▶";
    if (player.finished && player.node) {
      markVisited(player.node.id);
      const next = atlas.next(player.node.id);
      $("subtitle").innerHTML = "看完了。" + (next.length ? "接下来：" + next.map(link).join("") : "这是最后一个节点，回到概念图看看别的分支。");
    }
  },
  update(player, part) {
    if (!scrubbing) scrub.value = String(Math.round((1000 * player.time) / player.total));
    $("clock").textContent = `${clock(player.time)} / ${clock(player.total)}`;
    $("parts").querySelectorAll("button").forEach((b, k) => b.classList.toggle("active", player.parts[k] === part));
    if (!player.finished) {
      const seg = player.segs[player.current];
      $("subtitle").textContent = seg && player.time < seg.end + 0.5 ? spoken(seg.text) : "";
    }
  },
};

const player = new Player(fig, voice, ui);
scrub.addEventListener("input", () => {
  scrubbing = true;
  player.seek((Number(scrub.value) / 1000) * player.total);
});
scrub.addEventListener("change", () => { scrubbing = false; });
$("play").onclick = () => player.toggle();
$("prev").onclick = () => player.step(-1);
$("next").onclick = () => player.step(1);
$<HTMLSelectElement>("speed").onchange = (e) => player.setSpeed(Number((e.target as HTMLSelectElement).value));

const voiceSelect = $<HTMLSelectElement>("voice");
function fillVoices() {
  const opts = voice.options();
  if (!opts.some(([v]) => v === voice.mode)) voice.mode = "auto";
  voiceSelect.innerHTML = opts.map(([v, label]) => `<option value="${v}">${label}</option>`).join("");
  voiceSelect.value = voice.mode;
}
voice.onchange = fillVoices;
fillVoices();
voiceSelect.onchange = () => {
  if (!player.node) return;
  const frac = player.total ? player.time / player.total : 0;
  const wasPlaying = player.playing;
  player.pause();
  voice.setMode(voiceSelect.value);
  player.load(player.node, player.scenes);
  player.seek(frac * player.total);
  if (wasPlaying) player.play();
};

document.addEventListener("keydown", (e) => {
  if ($("node-view").hidden || (e.target as HTMLElement).tagName === "SELECT") return;
  if (e.code === "Space") {
    e.preventDefault();
    player.toggle();
  }
  if (e.code === "ArrowRight") player.step(1);
  if (e.code === "ArrowLeft") player.step(-1);
  if (e.code === "Escape") location.hash = "#/";
});

new ResizeObserver(() => {
  fig.resize();
  player.dirty = true;
}).observe($("stage"));

// ---------- 路由 ----------
let userGesture = false;
document.addEventListener("pointerdown", () => { userGesture = true; }, { capture: true });
let routeTicket = 0;

async function route() {
  const ticket = ++routeTicket;
  const node = atlas.get(location.hash.match(/^#\/node\/(\w+)/)?.[1] ?? "");
  $("graph-view").hidden = !!node;
  $("node-view").hidden = !node;
  player.pause();
  if (!node) {
    voice.stop();
    graph.show(visited);
    return;
  }
  try {
    const [scenes, baked] = await Promise.all([atlas.scenes(node), atlas.voice(node)]);
    if (ticket !== routeTicket) return;
    voice.useBaked(baked);
    fillVoices();
    fig.resize();
    player.load(node, scenes);
    if (userGesture) player.play();
  } catch (err) {
    console.error(err);
    $("subtitle").textContent = `节点加载失败：${(err as Error).message}`;
  }
}
window.addEventListener("hashchange", route);
route();

// 便于在浏览器控制台调试：roboatlas.player.seek(秒)
Object.assign(window, { roboatlas: { atlas, fig, player } });
