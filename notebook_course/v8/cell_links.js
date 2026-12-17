// Notebook 7 opens other notebooks through /tree, dropping the cell fragment.
// Preserve same-origin course links, including the fragment, in a new tab.
document.addEventListener("click", event => {
  const link = event.target.closest("a[href]");
  if (!link || link.origin !== location.origin || !link.hash.startsWith("#cell-id=")) return;
  // Notebook's default scroll can leave just the heading above the bottom edge.
  if (link.pathname === location.pathname && window.jupyterapp?.shell.currentWidget?.context) {
    if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    event.stopPropagation();
    event.preventDefault();
    if (location.hash !== link.hash) history.pushState(history.state, "", link.hash);
    openCourseCell();
    return;
  }
  if (!link.pathname.startsWith("/files/notebook_course/v8/notebooks/") ||
      !link.pathname.endsWith(".ipynb")) return;
  event.stopPropagation();
  event.preventDefault();
  window.open(link.pathname.replace(/^\/files\//, "/notebooks/") + link.hash, "_blank", "noopener");
}, true);

// Wait for the document model before scrolling: at startup the router may
// receive the URL before there is a current notebook to receive its fragment.
async function openCourseCell() {
  const match = /^#cell-id=([\w-]+)$/.exec(location.hash);
  if (!match || !location.pathname.startsWith("/notebooks/notebook_course/v8/notebooks/")) return;
  const panel = window.jupyterapp?.shell.currentWidget;
  if (!panel?.context) {
    if (performance.now() < 30000) requestAnimationFrame(openCourseCell);
    return;
  }
  await window.jupyterapp.restored;
  await panel.context.ready;
  const notebook = panel.content;
  const index = notebook.widgets.findIndex(cell => cell.model.id === match[1]);
  if (index < 0 || location.hash !== match[0]) return;
  notebook.activeCellIndex = index;
  // Cell heights change as long C++ editors and figures enter the viewport.
  // Stop as soon as the reader moves on.
  const cell = notebook.widgets[index];
  const cancelled = new AbortController();
  const cancel = () => cancelled.abort();
  for (const type of ["wheel", "pointerdown", "keydown"]) {
    window.addEventListener(type, cancel, {signal: cancelled.signal, passive: true});
  }
  const active = () => !cancelled.signal.aborted && location.hash === match[0] && notebook.activeCellIndex === index;
  try {
    for (let pass = 0; pass < 3 && active(); pass++) {
      if (!cell.inViewport) await notebook.scrollToItem(index, "center");
      if (active() && cell.inViewport) cell.node.scrollIntoView({block: "start"});
      await new Promise(resolve => setTimeout(resolve, 250));
    }
  } finally {
    cancel();
  }
}
window.addEventListener("load", openCourseCell, {once: true});
window.addEventListener("popstate", openCourseCell);

// The fourth chapter has two Markdown cells and three plain-text answers.
// Keep the draft in notebook metadata, so restarting the kernel is harmless.
if (location.pathname.startsWith("/notebooks/notebook_course/v8/notebooks/04_")) {
  window.addEventListener("load", async () => {
    const until = performance.now() + 30000;
    while (!window.jupyterapp?.shell.currentWidget?.context) {
      if (performance.now() > until) return;
      await new Promise(resolve => setTimeout(resolve, 100));
    }
    const panel = window.jupyterapp.shell.currentWidget;
    await panel.context.ready;
    await window.jupyterapp.restored;
    const notebook = panel.content;
    const fields = {
      "v8-04-writing-plan": ["planner"],
      "v8-04-writing-control": ["controller", "reflection"]
    };
    let timer, revision = 0, saved = 0, saving = false;
    const setStatus = message => {
      for (const node of notebook.node.querySelectorAll(".mrpc-save-status")) node.textContent = message;
    };
    async function save() {
      if (saving || saved === revision) return;
      const current = revision;
      saving = true;
      try {
        await panel.context.save();
        saved = current;
        if (saved === revision) setStatus("已保存");
      } catch {
        setStatus("未保存，请按 Ctrl+S 重试");
      } finally {
        saving = false;
        if (current !== revision) void save();
      }
    }
    function render() {
      for (const cell of notebook.widgets) {
        const keys = fields[cell.model.id];
        if (!keys || !cell.node.isConnected) continue;
        const boxes = cell.node.querySelectorAll(".jp-RenderedHTMLCommon blockquote");
        keys.forEach((key, index) => {
          const box = boxes[index];
          if (!box || box.querySelector("textarea")) return;
          const name = "mrpc_text_" + key;
          const input = document.createElement("textarea");
          // Use the question title for accessibility, even when the hint is empty.
          input.setAttribute("aria-label", box.previousElementSibling?.textContent.trim() || key);
          const hint = box.textContent.trim();
          if (hint) input.placeholder = hint;
          input.rows = 3;
          input.spellcheck = false;
          input.style.cssText = "width:100%;box-sizing:border-box;resize:vertical;font:inherit;line-height:1.55;padding:8px 10px;border:1px solid var(--jp-border-color1);border-radius:4px;background:var(--jp-layout-color0);color:var(--jp-ui-font-color1)";
          input.value = cell.model.getMetadata(name) || "";
          const counter = document.createElement("small");
          const status = document.createElement("small");
          status.className = "mrpc-save-status";
          status.style.marginLeft = "12px";
          if (cell.model.getMetadata(name) !== undefined && saved === revision) {
            status.textContent = "已保存";
          }
          const count = () => {
            const size = Array.from(input.value).length;
            counter.textContent = size + " / 150 字" + (size > 150 ? "，请删减后再提交" : "");
            counter.style.color = size > 150 ? "var(--jp-error-color1)" : "";
          };
          input.addEventListener("input", () => {
            count();
            cell.model.setMetadata(name, input.value);
            revision++;
            setStatus("正在保存…");
            clearTimeout(timer);
            timer = setTimeout(save, 450);
          });
          input.addEventListener("blur", save);
          for (const kind of ["mousedown", "dblclick", "keydown"]) {
            input.addEventListener(kind, event => {
              if ((event.ctrlKey || event.metaKey) && event.key?.toLowerCase() === "s") {
                event.preventDefault();
                void save();
              }
              event.stopPropagation();
            });
          }
          box.style.cssText = "margin:4px 0 12px;border:0;padding:0";
          box.replaceChildren(input, counter, status);
          count();
        });
      }
    }
    // Notebook 7 unmounts and recreates off-screen Markdown cells.
    const observer = new MutationObserver(render);
    observer.observe(notebook.node, {subtree: true, childList: true});
    panel.disposed.connect(() => observer.disconnect());
    render();
  }, {once: true});
}
