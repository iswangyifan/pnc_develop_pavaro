import React, { useCallback, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { VirtualSceneWindow } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { virtualSceneLibraryToPbTxt, type VirtualSceneConfig, type VirtualSceneLibraryConfig } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import '../../../safety_guardian/tools/visualizer/web/src/styles.css';
import './style.css';

function Editor() {
  const [selection, setSelection] = useState<{library: VirtualSceneLibraryConfig; scene?: VirtualSceneConfig; loaded: boolean}>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('预览速度、路面仅作参照；运行将使用真实闭环的自车状态和路网。');
  const select = useCallback((library: VirtualSceneLibraryConfig, scene: VirtualSceneConfig | undefined, loaded: boolean) => setSelection({library, scene, loaded}), []);
  async function run() {
    if (!selection?.scene || !selection.loaded || busy) return;
    setBusy(true);
    setMessage('正在将当前场景提交给合成闭环…');
    try {
      const response = await fetch(`/api/virtual-scene/run/${selection.scene.id}`, {
        method: 'POST', headers: {'Content-Type': 'text/plain; charset=utf-8'},
        body: virtualSceneLibraryToPbTxt(selection.library),
      });
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || `运行失败 (${response.status})`);
      setMessage('场景已运行。当前编辑已用于本次运行；需保存 pb.txt 才能持久保留。');
      window.parent.postMessage({type: 'synthetic-scene-running'}, window.location.origin);
    } catch (error) {
      setMessage(error instanceof Error ? error.message : '运行失败，请检查仿真连接后重试。');
    } finally { setBusy(false); }
  }
  return <>
    <div className="synthetic-runbar">
      <div><strong>场景编辑与运行</strong><span role="status">{selection?.loaded ? message : '正在读取合成闭环场景库；若加载失败，请连接仿真后刷新重试。'}</span></div>
      <button disabled={!selection?.loaded || !selection.scene || busy} onClick={() => void run()}>{busy ? '提交中…' : `运行当前场景${selection?.scene ? ` #${selection.scene.id}` : ''}`}</button>
    </div>
    <VirtualSceneWindow onSelectionChange={select} />
  </>;
}
createRoot(document.getElementById('root')!).render(<Editor />);
