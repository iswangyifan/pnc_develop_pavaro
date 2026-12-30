import { useEffect, useLayoutEffect, useRef, useState } from 'react';

type Step = { sel: string[]; title: string; body: string };
const STEPS: Step[] = [
  { sel: ['.virtual-scene-layout aside'], title: '选择场景', body: '可跨分类搜索名称或编号，点列表切换场景。需要新建时点<b>新建场景</b>；分类、编号和名称收在<b>场景管理</b>里。' },
  { sel: ['.clip-timeline'], title: '编排动作', body: '点击故事板中的动作片段，右侧直接编辑这一段。拖片段右缘改时长，空格播放或暂停。地图只是<b>编排预览</b>，不是闭环结果。' },
  { sel: ['.virtual-scene-objects'], title: '场景对象大纲与属性编辑', body: '右侧顶部常驻<b>场景对象</b>大纲（道路、自车、领航车、全部目标及复制/撤销/吸附），收起左侧场景库也随时可点；下方紧贴当前选中对象的详细属性与行为事件。' },
  { sel: ['button[aria-controls="case-drawer"]'], title: '配置并运行', body: '点<b>配置并运行</b>，填写道路、初速和时长。运行使用<b>当前编辑稿快照</b>，不用先保存。需要复用时再保存用例快照。' },
  { sel: ['.workflow-nav'], title: '查看结果', body: '提交后自动定位本次任务，可查看进度、打开回放和下载录包。执行完成不等于算法通过。' },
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
      <small className="build-stamp">前端构建时间（UTC）　{__BUILD_STAMP__}</small>
    </div>
  </div>;
}
