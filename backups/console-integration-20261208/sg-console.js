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
    if (library && managedRun) {location.href='/?panel=virtual-scene';return;}
    if (library && !editor.getAttribute('src')) editor.src = 'editor/index.html';
    const url=new URL(location.href);if(library)url.searchParams.set('panel','virtual-scene');else url.searchParams.delete('panel');
    history.replaceState(null, '', url.pathname+url.search);
    if (!library) window.dispatchEvent(new Event('resize'));
  }
  document.getElementById('tab-runtime').onclick = () => tab(false);
  document.getElementById('tab-library').onclick = () => tab(true);
  document.getElementById('stop-library').onclick = async () => {
    try {
      const response = await fetch(apiPath('/api/virtual-scene/stop'), {method: 'POST'});
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || '停止失败');
      await status();
    } catch (error) { connection.textContent = error.message || '停止失败，请检查仿真连接'; }
  };
  window.addEventListener('message', event => {
    if (event.origin !== location.origin || event.source !== editor.contentWindow) return;
    if (event.data?.type === 'synthetic-scene-running') {window.sceneWorkbench?.live();tab(false);}
  });
  async function status() {
    try {
      const response = await fetch(apiPath('/api/virtual-scene/status'), {cache: 'no-store'});
      if (!response.ok) throw new Error();
      const data = await response.json();
      if (managedRun) {connection.textContent=data.running?'独立运行 · 只读监控':'独立记录 · 只读查看';return;}
      const batchResponse = await fetch(apiPath('/api/virtual-scene/batch'), {cache: 'no-store'});
      if (batchResponse.ok) {
        const batch = await batchResponse.json();
        if (batch.active) {
          const item = batch.cases[batch.current_index];
          connection.textContent = `批跑 ${batch.completed}/${batch.total} · #${item.id} · ${batch.status === 'preparing' ? '复位准备' : batch.paused ? '已暂停' : '运行中'} · ${item.elapsed_sec.toFixed(1)}/${item.duration_sec.toFixed(1)}s`;
          return;
        }
        if (!data.active && (batch.status === 'completed' || batch.status === 'stopped' || batch.status === 'failed')) {
          connection.textContent = `批跑${batch.status === 'completed' ? '已完成' : batch.status === 'stopped' ? '已停止' : '失败'} · ${batch.completed}/${batch.total} 例`;
          return;
        }
      }
      connection.textContent = data.active ? `场景 #${data.id} · ${data.count} 个目标 · ${data.running ? '运行中' : '已结束'}` : '合成闭环已连接 · 未运行场景库';
    } catch { connection.textContent = '仿真未连接或组件待更新'; }
  }
  tab(new URLSearchParams(location.search).get('panel') === 'virtual-scene');
  void status();
  setInterval(status, 1500);
})();
