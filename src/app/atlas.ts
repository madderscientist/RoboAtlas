// 节点的发现与加载。每个节点是 nodes/<id>/ 一个目录：
//   node.json  —— 标题、图上标签、摘要、前置节点（requires）、场景列表（时长 + 台词），格式见 nodes/node.schema.json
//   scenes.ts  —— 每个场景导出一个同名函数（类型 Scene）
// 新增节点只需新建目录；概念图的边完全由各节点的 requires 决定。
import type { Fig } from "@/engine/fig";

interface NarrationLine {
  /** 场景内第几秒开始念 */
  at: number;
  text: string;
}

interface SceneSpec {
  /** 对应 scenes.ts 里导出的函数名 */
  id: string;
  /** 节点有多段场景时，显示在分段按钮上 */
  name?: string;
  /** 画面时长（秒）；台词念不完时播放器会自动放慢画面 */
  duration: number;
  narration: NarrationLine[];
}

interface NodeSpec {
  title: string;
  /** 概念图上显示的文字，可用 \n 换行 */
  label: string;
  summary: string;
  /** 前置节点 id：图上画一条从前置节点指向本节点的边 */
  requires: string[];
  scenes: SceneSpec[];
}

export interface AtlasNode extends NodeSpec {
  id: string;
}

/** 场景动画：给定时刻 t（秒）画出整帧画面 */
export type Scene = (fig: Fig, t: number, duration: number, title: string) => void;
export type SceneModule = Record<string, Scene>;

const specs = import.meta.glob<NodeSpec>("../../nodes/*/node.json", { eager: true, import: "default" });
const sceneModules = import.meta.glob<SceneModule>("../../nodes/*/scenes.ts");

export class Atlas {
  readonly nodes: AtlasNode[];
  private byId: Map<string, AtlasNode>;

  constructor() {
    this.nodes = Object.entries(specs).map(([path, spec]) => ({ ...spec, id: path.split("/").at(-2)! }));
    this.byId = new Map(this.nodes.map((n) => [n.id, n]));
    for (const node of this.nodes) {
      node.requires = node.requires.filter((dep) => {
        if (this.byId.has(dep)) return true;
        console.warn(`节点 ${node.id} 的前置节点 ${dep} 不存在，已忽略`);
        return false;
      });
    }
  }

  get(id: string): AtlasNode | undefined {
    return this.byId.get(id);
  }

  /** 以 id 为前置的节点 */
  next(id: string): AtlasNode[] {
    return this.nodes.filter((n) => n.requires.includes(id));
  }

  /** 按需加载场景代码，并检查 node.json 里的每个场景都有对应函数 */
  async scenes(node: AtlasNode): Promise<SceneModule> {
    const load = sceneModules[`../../nodes/${node.id}/scenes.ts`];
    if (!load) throw new Error(`缺少 nodes/${node.id}/scenes.ts`);
    const module = await load();
    const missing = node.scenes.filter((s) => typeof module[s.id] !== "function").map((s) => s.id);
    if (missing.length) throw new Error(`nodes/${node.id}/scenes.ts 缺少场景函数：${missing.join(", ")}`);
    return module;
  }
}
