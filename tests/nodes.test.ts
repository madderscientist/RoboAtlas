// 检查每个节点：node.json 符合格式、前置关系成图（无环）、场景函数齐全，且每个场景在整个时长内都能画出来、公式都能被 KaTeX 解析。
import { readdirSync, readFileSync } from "node:fs";
import Ajv2020 from "ajv/dist/2020";
import katex from "katex";
import { describe, expect, it } from "vitest";
import { Atlas } from "@/app/atlas";
import { Fig } from "@/engine/fig";
import { notation } from "@/engine/notation";

const NODES = new URL("../nodes/", import.meta.url);
const dirs = readdirSync(NODES, { withFileTypes: true }).filter((d) => d.isDirectory()).map((d) => d.name).sort();
const atlas = new Atlas();

/** 不真正画图的 Fig：canvas 调用全部忽略，只收集文字 */
function recordingFig() {
  const ctx = new Proxy({} as Record<string | symbol, unknown>, {
    get: (target, key) => (key in target ? target[key] : () => {}),
    set: (target, key, value) => { target[key] = value; return true; },
  });
  const canvas = { getContext: () => ctx, width: 1280, height: 720 } as unknown as HTMLCanvasElement;
  const fig = new Fig(canvas, {} as HTMLElement);
  const texts: string[] = [];
  fig.text = (_x, _y, s) => { texts.push(s); };
  fig.eq = (_x, _y, pieces, opts) => {
    texts.push(...pieces.map(([s]) => s), ...(opts?.braces ?? []).map((b) => b.label));
  };
  return { fig, texts };
}

describe("节点目录", () => {
  it("每个目录都被发现", () => {
    expect(atlas.nodes.map((n) => n.id).sort()).toEqual(dirs);
  });

  const validate = new Ajv2020({ allErrors: true }).compile(JSON.parse(readFileSync(new URL("node.schema.json", NODES), "utf8")));
  it.each(dirs)("%s/node.json 符合 node.schema.json", (id) => {
    const ok = validate(JSON.parse(readFileSync(new URL(`${id}/node.json`, NODES), "utf8")));
    expect(validate.errors ?? []).toEqual([]);
    expect(ok).toBe(true);
  });

  it("前置节点都存在且没有环", () => {
    for (const node of atlas.nodes) {
      for (const dep of node.requires) expect(atlas.get(dep), `${node.id} → ${dep}`).toBeDefined();
    }
    const state = new Map<string, "visiting" | "done">();
    const visit = (id: string, path: string[]) => {
      expect(state.get(id), `环：${[...path, id].join(" → ")}`).not.toBe("visiting");
      if (state.get(id) === "done") return;
      state.set(id, "visiting");
      for (const dep of atlas.get(id)!.requires) visit(dep, [...path, id]);
      state.set(id, "done");
    };
    for (const node of atlas.nodes) visit(node.id, []);
  });
});

describe.each(dirs)("节点 %s", (id) => {
  const node = atlas.get(id)!;

  it("台词按时间排列，且都在场景时长内", () => {
    for (const scene of node.scenes) {
      const times = scene.narration.map((line) => line.at);
      expect(times).toEqual([...times].sort((a, b) => a - b));
      expect(Math.max(...times)).toBeLessThan(scene.duration);
    }
  });

  it("每个场景都能画出来，公式都能解析", async () => {
    const scenes = await atlas.scenes(node);
    const { fig, texts } = recordingFig();
    for (const scene of node.scenes) {
      for (let k = 0; k <= 40; k++) {
        fig.begin();
        scenes[scene.id](fig, (scene.duration * k) / 40, scene.duration, node.title);
      }
    }
    expect(texts.length).toBeGreaterThan(0);
    for (const tex of new Set(texts.flatMap((s) => s.match(/\$[^$]+\$/g) ?? []))) {
      expect(() => katex.renderToString(notation(tex.slice(1, -1)), { throwOnError: true }), tex).not.toThrow();
    }
  });
});
