import { describe, expect, it } from "vitest";
import { notation } from "@/engine/notation";

describe("记号约定", () => {
  it.each([
    ["\\tau = J^\\top F", "{\\vec{\\tau}} = {\\mathbf{J}}^\\top {\\vec{F}}"],
    ["\\Lambda a", "{\\boldsymbol{\\Lambda}} {\\vec{a}}"],
    ["\\ddot q", "{\\vec{\\ddot q}}"],
    ["\\dot J\\dot q", "\\dot{\\mathbf{J}}{\\vec{\\dot q}}"],
    ["v_{ci} = J_{ci}\\,\\dot q", "{\\vec{v}}_{ci} = {\\mathbf{J}}_{ci}\\,{\\vec{\\dot q}}"],
  ])("向量加箭头、矩阵加粗：%s", (tex, expected) => {
    expect(notation(tex)).toBe(expected);
  });

  it.each(["q_1", "\\tau_2", "M_{12}", "a_x", "\\ddot q_2"])("分量保持标量：%s", (tex) => {
    expect(notation(tex)).toBe(tex);
  });

  it("J_1、J_2 是雅可比的列，加箭头", () => {
    expect(notation("J_1")).toBe("{\\vec{J}}_1");
  });

  it("\\mathit{} 和 \\mathrm{} 里的内容原样保留", () => {
    expect(notation("\\frac{1}{2} m \\mathit{v}^2")).toBe("\\frac{1}{2} m \\mathit{v}^2");
    expect(notation("3\\ \\mathrm{N\\cdot m}")).toBe("3\\ \\mathrm{N\\cdot m}");
    expect(notation("\\operatorname{atan2}(y, x)")).toBe("\\operatorname{atan2}(y, x)");
  });

  it("命令名里的字母不受影响", () => {
    expect(notation("\\approx \\partial \\theta")).toBe("\\approx \\partial \\theta");
  });
});
