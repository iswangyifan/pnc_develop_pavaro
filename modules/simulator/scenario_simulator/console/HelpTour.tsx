import { useEffect, useLayoutEffect, useRef, useState } from 'react';

type Step = { sel: string[]; title: string; body: string };
const STEPS: Step[] = [
  { sel: ['.runbar-context'], title: '顶栏上下文', body: '当前 <b>case · 来源</b>（磁盘库/已保存用例）与 <b>● 未保存</b>圆点。任何未落盘修改都会亮；保存后消失。' },
  { sel: ['.virtual-scene-layout aside'], title: '左栏 · 场景库', body: '选<b>大类/case</b> 编辑目标与动作；<b>路面参照仅预览</b>、不改运行道路。「保存 pb.txt」写磁盘库（快速运行读它）。' },
  { sel: ['.virtual-scene-objects', '.virtual-scene-section-label'], title: '右栏 · 目标定义', body: '三分组：<b>它是谁·感知属性</b> / <b>从哪开始·出生点</b> / <b>怎么动·动作线</b>。点画布或时间轴的目标/片段会联动到这里。' },
  { sel: ['button[title^="写磁盘场景库"]'], title: '保存 pb.txt', body: '写<b>磁盘场景库</b>：快速运行/快速批跑读它；自动备份+原子替换。<b>独立运行/队列不读这里</b>，读「保存完整用例」快照。' },
  { sel: ['button[aria-controls="case-drawer"]'], title: '用例配置', body: '抽屉填环境 + <b>保存完整用例</b>（独立运行/队列读的快照，修订+1）+ 独立运行/批量队列。与保存 pb.txt 是<b>两条路</b>；运行不自动保存。' },
  { sel: ['.clip-timeline'], title: '行为时间轴', body: '<b>拖片段</b>重排、<b>拖右缘</b>改时长、<b>空格</b>播放/暂停、拖刻度/方向键定位；点击片段高亮右栏对应动作。' },
  { sel: ['.scene-object'], title: '画布拖目标', body: '按住<b>目标车体</b>拖动 = 改出生点（整条轨迹平移）；拖空白 = 平移视图；测距模式下拖拽让位给测距。' },
];
const clamp = (v: number, a: number, b: number) => Math.max(a, Math.min(b, v));
export function HelpTour({ open, onClose }: { open: boolean; onClose: () => void }) {
  const [idx, setIdx] = useState(0);
  const [rect, setRect] = useState<{ left: number; top: number; width: number; height: number } | null>(null);
  const [card, setCard] = useState({ left: 20, top: 20 });
  const cardRef = useRef<HTMLDivElement>(null);
  useEffect(() => { if (open) setIdx(0); }, [open]);
  useLayoutEffect(() => {
    if (!open) return;
    const compute = () => {
      const step = STEPS[idx];
      let r: DOMRect | null = null;
      for (const s of step.sel) { const e = document.querySelector(s); if (e) { const b = e.getBoundingClientRect(); if (b.width > 1 && b.height > 1) { r = b; break; } } }
      if (!r) { setRect(null); return; }
      const pad = 8;
      const rc = { left: Math.max(6, r.left - pad), top: Math.max(6, r.top - pad), width: Math.min(innerWidth - 6, r.right + pad) - Math.max(6, r.left - pad), height: Math.min(innerHeight - 6, r.bottom + pad) - Math.max(6, r.top - pad) };
      setRect(rc);
      const cw = 280, ch = cardRef.current?.offsetHeight ?? 170;
      let cl = rc.left + rc.width / 2 - cw / 2, ct = rc.top + rc.height + 14;
      if (ct + ch > innerHeight - 10) ct = rc.top - ch - 14;
      if (ct < 10) ct = clamp(rc.top, 10, innerHeight - ch - 10);
      setCard({ left: clamp(cl, 10, innerWidth - cw - 10), top: ct });
    };
    compute();
    window.addEventListener('resize', compute); window.addEventListener('scroll', compute, true);
    return () => { window.removeEventListener('resize', compute); window.removeEventListener('scroll', compute, true); };
  }, [open, idx]);
  useEffect(() => {
    if (!open) return;
    const k = (e: KeyboardEvent) => { if (e.key === 'Escape') onClose(); if (e.key === 'ArrowRight') setIdx(i => Math.min(STEPS.length - 1, i + 1)); if (e.key === 'ArrowLeft') setIdx(i => Math.max(0, i - 1)); };
    window.addEventListener('keydown', k); return () => window.removeEventListener('keydown', k);
  }, [open, onClose]);
  if (!open) return null;
  const cw = 280, ch = cardRef.current?.offsetHeight ?? 170;
  const cc = { x: card.left + cw / 2, y: card.top + ch / 2 };
  const rc = rect ? { x: rect.left + rect.width / 2, y: rect.top + rect.height / 2 } : null;
  const p1 = rect && rc ? { x: clamp(cc.x, rect.left, rect.left + rect.width), y: clamp(cc.y, rect.top, rect.top + rect.height) } : null;
  const p2 = rect && rc ? { x: clamp(rc.x, card.left, card.left + cw), y: clamp(rc.y, card.top, card.top + ch) } : null;
  const shade = rect ? `M0 0H${innerWidth}V${innerHeight}H0Z M${rect.left} ${rect.top}h${rect.width}v${rect.height}h${-rect.width}Z` : '';
  return <div className="guide-overlay show">
    <svg className="guide-svg" aria-hidden="true">
      {rect && <path className="guide-shade" fillRule="evenodd" d={shade} />}
      {rect && p1 && p2 && <line className="guide-line" x1={p1.x} y1={p1.y} x2={p2.x} y2={p2.y} />}
      {rect && p1 && <circle className="guide-anchor" cx={p1.x} cy={p1.y} r={3.2} />}
      {rect && <rect className="guide-frame" x={rect.left} y={rect.top} width={rect.width} height={rect.height} rx={10} ry={10} />}
    </svg>
    <div className="guide-card" ref={cardRef} style={{ left: card.left, top: card.top }} role="dialog" aria-label="页面引导">
      <div className="guide-kicker"><span>页面引导</span><span>{idx + 1}/{STEPS.length}</span></div>
      <div className="guide-title">{STEPS[idx].title}</div>
      <div className="guide-body" dangerouslySetInnerHTML={{ __html: STEPS[idx].body }} />
      <div className="guide-actions">
        <button disabled={idx === 0} onClick={() => setIdx(i => i - 1)}>上一步</button>
        <button onClick={onClose}>跳过</button>
        <button className="primary" onClick={() => idx >= STEPS.length - 1 ? onClose() : setIdx(i => i + 1)}>{idx >= STEPS.length - 1 ? '完成' : '下一步'}</button>
      </div>
    </div>
  </div>;
}
