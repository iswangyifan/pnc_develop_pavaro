'use strict';
(() => {
  const app = document.getElementById('app');
  const editor = document.getElementById('library-editor');
  const connection = document.getElementById('console-connection');
  const workspace = document.getElementById('library-workspace');
  const runViews = document.getElementById('run-views');
  const libraryTab = document.getElementById('tab-library');
  const quick=document.getElementById('quick-editor');
  const quickTab=document.getElementById('tab-quick');
  let currentPanel='',editorReady=false,pendingDraft=null;
  let professionalDraft=null;
  function returnToQuick(){
    if(currentPanel==='quick-start')quick.contentWindow.postMessage({type:'quick-show',draft:professionalDraft},location.origin);
  }
  function switchKey(e){
    if(managedRun||!['quick-start','virtual-scene'].includes(currentPanel)||e.repeat||e.defaultPrevented||
       e.altKey||e.ctrlKey||e.metaKey||e.shiftKey||e.target.closest?.('input,textarea,select,[contenteditable]')||
       e.target.ownerDocument?.querySelector('dialog[open]'))return;
    if(e.key==='1'||e.key==='2'){
      e.preventDefault();
      tab(e.key==='1'?'quick-start':'virtual-scene');
    }
  }
  window.addEventListener('keydown',switchKey);
  for(const frame of [editor,quick])frame.addEventListener('load',()=>{
    frame.contentWindow.addEventListener('keydown',switchKey);
    if(frame===quick)returnToQuick();
  });
  function transfer(){
    if(!pendingDraft||!editorReady||currentPanel!=='virtual-scene')return;
    editor.contentWindow.postMessage({type:'quick-open',draft:pendingDraft},location.origin);
    pendingDraft=null;
  }
  const runsTab = document.getElementById('tab-runs');
  const runtimeTab = document.getElementById('tab-runtime');
  const recordsTab = document.getElementById('tab-records');
  const records=document.createElement('iframe');
  records.id='run-records';records.title='独立用例运行记录';records.hidden=true;
  workspace.append(records);
  const defaultPanel = managedRun ? 'runtime' : 'case-runs';
  function tab(panel=defaultPanel, updateHistory=true) {
    const fast=panel==='quick-start',library=panel==='virtual-scene',recording=panel==='case-runs',embedded=fast||library||recording;
    if(fast&&managedRun){location.href='/?panel=quick-start';return;}
    if(currentPanel==='quick-start'&&!fast&&quick.getAttribute('src')){
      quick.contentWindow.postMessage({type:'quick-hide',transfer:library},location.origin);
    }
    const returning=fast&&currentPanel==='virtual-scene'&&quick.hasAttribute('src');
    currentPanel=panel;
    if(returning)returnToQuick();
    quick.hidden=!fast;
    quickTab.setAttribute('aria-pressed',String(fast));
    if(fast&&!quick.getAttribute('src')){
      const template=new URLSearchParams(location.search).get('template');
      quick.src='design/quick-start/index.html?embedded=1'+(template?'#'+encodeURIComponent(template):'');
    }
    if (library && managedRun) {location.href='/?panel=virtual-scene';return;}
    app.classList.toggle('library-active', embedded);
    workspace.hidden = !embedded;
    runViews.hidden = library||fast;
    document.getElementById('runtime-purpose').hidden = embedded || !!managedRun;
    libraryTab.setAttribute('aria-pressed', String(library));
    runsTab.setAttribute('aria-pressed', String(!library&&!fast));
    runtimeTab.setAttribute('aria-current', embedded ? 'false' : 'page');
    recordsTab.setAttribute('aria-current', recording ? 'page' : 'false');
    editor.hidden=!library;records.hidden=!recording;
    if (library && !editor.getAttribute('src')) editor.src = 'editor/index.html';
    if(library)transfer();
    if (recording && !records.getAttribute('src')) records.src='editor/index.html?panel=case-runs';
    const url=new URL(location.href);if(embedded||!managedRun)url.searchParams.set('panel',panel);else url.searchParams.delete('panel');
    if(updateHistory && url.search !== location.search) history.pushState(null, '', url.pathname+url.search);
    if (!embedded) window.dispatchEvent(new Event('resize'));
  }
  if (managedRun) runtimeTab.textContent = '独立监控与回看';
  else runtimeTab.remove();
  runtimeTab.onclick = () => tab('runtime');
  quickTab.onclick = () => tab('quick-start');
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
    if(event.origin!==location.origin)return;
    const data=event.data;
    if(event.source===quick.contentWindow){
      if(data?.type==='quick-route'&&currentPanel==='quick-start'){
        const url=new URL(location.href);
        if(data.id)url.searchParams.set('template',data.id);else url.searchParams.delete('template');
        history.replaceState(null,'',url);
      }
      if(data?.type==='quick-switch'&&currentPanel==='quick-start')tab(data.panel==='case-runs'?'case-runs':'virtual-scene');
      if(data?.type==='quick-draft'&&currentPanel==='virtual-scene'){pendingDraft=data.draft;transfer();}
      return;
    }
    if(event.source===editor.contentWindow&&data?.type==='professional-ready'){
      editorReady=true;transfer();return;
    }
    if(event.source===editor.contentWindow&&data?.type==='professional-template'){
      professionalDraft=data.draft;
      return;
    }
    if(![editor.contentWindow,records.contentWindow].includes(event.source))return;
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
