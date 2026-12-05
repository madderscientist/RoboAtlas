// 概念图（Cytoscape + dagre 自上而下布局）与右侧的学习路线列表
import cytoscape from "cytoscape";
import dagre from "cytoscape-dagre";
import type { Atlas } from "./atlas";

cytoscape.use(dagre);

const FONT_SIZE = 15, LINE_HEIGHT = 1.4, FONT = "Noto Sans SC, Microsoft YaHei, sans-serif";

/** 节点框按标签文字的大小来定 */
function labelSize(label: string) {
  const ctx = document.createElement("canvas").getContext("2d")!;
  ctx.font = `${FONT_SIZE}px ${FONT}`;
  const lines = label.split("\n");
  return { w: Math.max(...lines.map((l) => ctx.measureText(l).width)), h: lines.length * FONT_SIZE * LINE_HEIGHT };
}

export class GraphView {
  private cy: cytoscape.Core;

  constructor(container: HTMLElement, private list: HTMLElement, private atlas: Atlas) {
    this.cy = cytoscape({
      container,
      elements: [
        ...atlas.nodes.map((n) => ({ data: { id: n.id, label: n.label, ...labelSize(n.label) } })),
        ...atlas.nodes.flatMap((n) => n.requires.map((dep) => ({ data: { id: `${dep}->${n.id}`, source: dep, target: n.id } }))),
      ],
      style: [
        {
          selector: "node",
          style: {
            shape: "round-rectangle", label: "data(label)", "text-wrap": "wrap", "text-valign": "center", "text-halign": "center",
            "font-size": FONT_SIZE, "font-family": FONT, width: "data(w)", height: "data(h)",
            padding: "14px", "background-color": "#fff", "border-width": 1.5, "border-color": "#1f77b4", color: "#1e2633",
            "line-height": LINE_HEIGHT,
          },
        },
        { selector: "node.done", style: { "border-color": "#2ca02c", "background-color": "#e9f6e9" } },
        { selector: "node:active, node.hover", style: { "background-color": "#e8f1f9", "border-width": 2, "overlay-opacity": 0 } },
        {
          selector: "edge",
          style: {
            width: 1.5, "line-color": "#c3cad3", "target-arrow-color": "#c3cad3", "target-arrow-shape": "triangle", "arrow-scale": 0.9,
            "curve-style": "bezier",
          },
        },
      ],
      layout: { name: "dagre", rankDir: "TB", nodeSep: 50, rankSep: 55, padding: 30 } as cytoscape.LayoutOptions,
      minZoom: 0.3,
      maxZoom: 2.5,
    });
    this.cy.on("tap", "node", (e) => { location.hash = `#/node/${e.target.id()}`; });
    this.cy.on("mouseover", "node", (e) => { e.target.addClass("hover"); container.style.cursor = "pointer"; });
    this.cy.on("mouseout", "node", (e) => { e.target.removeClass("hover"); container.style.cursor = ""; });
  }

  show(visited: Set<string>) {
    this.cy.nodes().forEach((n) => { n.toggleClass("done", visited.has(n.id())); });
    const order = this.cy.nodes().sort((a, b) => a.position("y") - b.position("y") || a.position("x") - b.position("x"));
    this.list.innerHTML = order.map((c) => {
      const n = this.atlas.get(c.id())!;
      return `<li class="${visited.has(n.id) ? "done" : ""}"><a href="#/node/${n.id}">${n.title}</a>` +
        `<span class="summary">${n.summary} · ${n.scenes.length} 段动画</span></li>`;
    }).join("");
    this.cy.resize();
    this.cy.fit(undefined, 30);
  }
}
