// Diagrams are written in mermaid inside the markdown; render them in the site's colours.
import mermaid from "https://cdn.jsdelivr.net/npm/mermaid@11.4.1/dist/mermaid.esm.min.mjs";

mermaid.initialize({
  startOnLoad: true,
  theme: "base",
  themeVariables: {
    fontFamily: '-apple-system, BlinkMacSystemFont, "Segoe UI", Helvetica, Arial, sans-serif',
    fontSize: "14px",
    primaryColor: "#ffffff",
    primaryBorderColor: "#111111",
    primaryTextColor: "#111111",
    lineColor: "#111111",
    secondaryColor: "#f4f4f4",
    tertiaryColor: "#fff4ec",
    noteBkgColor: "#fff4ec",
    noteBorderColor: "#e8590c",
  },
});
