import { fileURLToPath } from "node:url";
import { defineConfig } from "vite";

export default defineConfig({
  // 相对路径：构建结果放在任意子路径下（如 GitHub Pages 的 /RoboAtlas/）都能用
  base: "./",
  resolve: {
    alias: { "@": fileURLToPath(new URL("./src", import.meta.url)) },
  },
  // cytoscape + KaTeX 本身就有 ~700 kB；机械臂仿真数据 ~470 kB 只在用到的节点里按需加载
  build: { target: "es2022", chunkSizeWarningLimit: 1000 },
  server: { port: 8090 },
});
