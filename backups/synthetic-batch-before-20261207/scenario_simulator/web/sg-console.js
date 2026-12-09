'use strict';
(() => {
  const app = document.getElementById('app');
  const editor = document.getElementById('library-editor');
  const connection = document.getElementById('console-connection');
  function tab(library) {
    app.classList.toggle('library-active', library);
    document.getElementById('library-workspace').hidden = !library;
    document.getElementById('tab-runtime').setAttribute('aria-selected', String(!library));
    document.getElementById('tab-library').setAttribute('aria-selected', String(library));
    if (library && !editor.getAttribute('src')) editor.src = 'editor/index.html';
    history.replaceState(null, '', library ? '?panel=virtual-scene' : location.pathname);
    if (!library) window.dispatchEvent(new Event('resize'));
  }
  document.getElementById('tab-runtime').onclick = () => tab(false);
  document.getElementById('tab-library').onclick = () => tab(true);
  document.getElementById('stop-library').onclick = async () => {
    try {
      const response = await fetch('/api/virtual-scene/stop', {method: 'POST'});
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || '停止失败');
      await status();
    } catch (error) { connection.textContent = error.message || '停止失败，请检查仿真连接'; }
  };
  window.addEventListener('message', event => {
    if (event.origin !== location.origin || event.source !== editor.contentWindow) return;
    if (event.data?.type === 'synthetic-scene-running') tab(false);
  });
  async function status() {
    try {
      const response = await fetch('/api/virtual-scene/status', {cache: 'no-store'});
      if (!response.ok) throw new Error();
      const data = await response.json();
      connection.textContent = data.active ? `场景 #${data.id} · ${data.count} 个目标 · ${data.running ? '运行中' : '已结束'}` : '合成闭环已连接 · 未运行场景库';
    } catch { connection.textContent = '仿真未连接或组件待更新'; }
  }
  tab(new URLSearchParams(location.search).get('panel') === 'virtual-scene');
  void status();
  setInterval(status, 1500);
})();
