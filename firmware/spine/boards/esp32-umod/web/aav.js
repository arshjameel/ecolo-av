"use strict";
// The AAV pages' shared header: a status word with its colour (never colour alone), and SUN, the high-contrast mode.
const aav = {
  st(id, text, kind) { const e = document.getElementById(id); if (e) { e.textContent = text; e.className = "st" + (kind ? " " + kind : ""); } },
};
(() => {
  const h = document.documentElement, k = "aav-hc", b = document.getElementById("h-sun");
  if (localStorage.getItem(k) === "1") h.classList.add("hc");
  if (b) b.onclick = () => localStorage.setItem(k, h.classList.toggle("hc") ? "1" : "0");
})();
