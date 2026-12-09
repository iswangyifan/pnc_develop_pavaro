'use strict';
(() => {
  const app = document.getElementById('app');
  const editor = document.getElementById('library-editor');
  const connection = document.getElementById('console-connection');
  const workspace = document.getElementById('library-workspace');
  const runViews = document.getElementById('run-views');
  const libraryTab = document.getElementById('tab-library');
  const runsTab = document.getElementById('tab-runs');
  const runtimeTab = document.getElementById('tab-runtime');
  const recordsTab = document.getElementById('tab-records');
  const records=document.createElement('iframe');
  records.id='run-records';records.title='独立用例运行记录';records.hidden=true;
  workspace.append(records);
  const defaultPanel = managedRun ? 'runtime' : 'case-runs';
  function tab(panel=defaultPanel, updateHistory=true) {
    const library=panel==='virtual-scene',recording=panel==='case-runs',embedded=library||recording;
    if (library && managedRun) {location.href='/?panel=virtual-scene';return;}
    app.classList.toggle('library-active', embedded);
    workspace.hidden = !embedded;
    runViews.hidden = library;
    document.getElementById('runtime-purpose').hidden = embedded || !!managedRun;
    libraryTab.setAttribute('aria-pressed', String(library));
    runsTab.setAttribute('aria-pressed', String(!library));
    runtimeTab.setAttribute('aria-current', embedded ? 'false' : 'page');
    recordsTab.setAttribute('aria-current', recording ? 'page' : 'false');
    editor.hidden=!library;records.hidden=!recording;
    if (library && !editor.getAttribute('src')) editor.src = 'editor/index.html';
    if (recording && !records.getAttribute('src')) records.src='editor/index.html?panel=case-runs';
    const url=new URL(location.href);if(embedded||!managedRun)url.searchParams.set('panel',panel);else url.searchParams.delete('panel');
    if(updateHistory && url.search !== location.search) history.pushState(null, '', url.pathname+url.search);
    if (!embedded) window.dispatchEvent(new Event('resize'));
  }
  if (managedRun) runtimeTab.textContent = '独立监控与回看';
  runtimeTab.onclick = () => tab('runtime');
  libraryTab.onclick = () => tab('virtual-scene');
  runsTab.onclick = () => tab('case-runs');
  recordsTab.onclick = () => tab('case-runs');
  window.addEventListener('popstate',()=>tab(new URLSearchParams(location.search).get('panel')||defaultPanel,false));
  document.getElementById('stop-library').onclick = async () => {
    try {
      const response = await fetch(apiPath('/api/virtual-scene/stop'), {method: 'POST'});
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || '停止失败');
      await status();
    } catch (error) { connection.textContent = error.message || '停止失败，请检查仿真连接'; }
  };
  window.addEventListener('message', event => {
    if (event.origin !== location.origin || ![editor.contentWindow,records.contentWindow].includes(event.source)) return;
    if (event.data?.type === 'synthetic-scene-running') {window.sceneWorkbench?.live();tab('runtime');}
    if (event.data?.type === 'synthetic-run-created' && typeof event.data.id === 'string') {
      tab('case-runs');
      const focusRun = () => records.contentWindow.postMessage({type:'synthetic-select-run',id:event.data.id}, location.origin);
      if(records.contentDocument?.readyState==='complete' && records.contentDocument.querySelector('.run-center')) focusRun();
      else records.addEventListener('load', focusRun, {once:true});
    }
    if (event.data?.type === 'synthetic-workspace') tab(event.data.panel==='case-runs'?'case-runs':'virtual-scene');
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
      }
      connection.textContent = data.active ? `场景 #${data.id} · ${data.count} 个目标 · ${data.running ? '运行中' : '已结束'}` : '合成闭环已连接 · 未运行场景库';
    } catch { connection.textContent = '仿真未连接或组件待更新'; }
  }
  tab(new URLSearchParams(location.search).get('panel')||defaultPanel,false);
  void status();
  setInterval(status, 1500);
})();
