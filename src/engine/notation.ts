// 记号约定：向量加箭头、矩阵加粗，在公式交给 KaTeX 之前自动套用。
// 带数字或 x/y/z 下标的是分量（标量），但 J_1、J_2 是雅可比的列（向量）。个别地方要按标量显示时写 \mathit{v}。
const VECTORS = new Set(["q", "F", "v", "a", "p", "h", "e", "r", "\\tau"]);
const MATRICES = new Set(["J", "M", "K", "D", "\\Lambda"]);
const VERBATIM = new Set(["\\vec", "\\mathbf", "\\boldsymbol", "\\mathit", "\\mathrm", "\\text", "\\operatorname"]);

function groupEnd(tokens: string[], j: number): number {
  if (tokens[j] !== "{") return j;
  for (let depth = 0; j < tokens.length; j++) {
    if (tokens[j] === "{") depth++;
    else if (tokens[j] === "}" && --depth === 0) return j;
  }
  return tokens.length - 1;
}

const isSymbol = (tok: string | undefined) => tok !== undefined && (VECTORS.has(tok) || MATRICES.has(tok));

function styled(sym: string, sub: string, accent: string): string {
  const base = accent ? `${accent} ${sym}` : sym;
  if (sym === "J" && /^\d+$/.test(sub)) return `{\\vec{${base}}}`;
  if (/^(\d+|[xyz])$/.test(sub)) return base;
  // 箭头放在点的上面：\dot{\vec q} 在 KaTeX 里点会压住箭头
  if (VECTORS.has(sym)) return `{\\vec{${base}}}`;
  const bold = `${sym === "\\Lambda" ? "\\boldsymbol" : "\\mathbf"}{${sym}}`;
  return accent ? `${accent}{${bold}}` : `{${bold}}`;
}

export function notation(tex: string): string {
  const tokens = tex.match(/\\[a-zA-Z]+|\\.|[\s\S]/g) ?? [];
  let out = "";
  for (let i = 0; i < tokens.length; i++) {
    const tok = tokens[i];
    if (VERBATIM.has(tok)) {
      let j = i + 1;
      while (tokens[j] === " ") j++;
      j = groupEnd(tokens, j);
      out += tokens.slice(i, j + 1).join("");
      i = j;
      continue;
    }
    let k = i;
    if (tok === "\\dot" || tok === "\\ddot") {
      while (tokens[k + 1] === " ") k++;
      k = isSymbol(tokens[k + 1]) ? k + 1 : i;
    }
    if (!isSymbol(tokens[k])) {
      out += tok;
      continue;
    }
    const sub = tokens[k + 1] === "_" ? tokens.slice(k + 2, groupEnd(tokens, k + 2) + 1).join("").replace(/^\{|\}$/g, "") : "";
    out += styled(tokens[k], sub, k > i ? tok : "");
    i = k;
  }
  return out;
}
