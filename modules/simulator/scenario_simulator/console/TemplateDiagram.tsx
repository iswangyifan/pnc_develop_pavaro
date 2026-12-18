import type { FmeaTemplateId } from './fmeaTemplates';

const EGO_COLOR = '#2563eb';
const LEAD_COLOR = '#0d9488';
const OBJ_COLOR = '#f97316';
const WARN_COLOR = '#ef4444';

function Truck({ x, y, color, label, angle = 0 }: { x: number; y: number; color: string; label?: string; angle?: number }) {
  return (
    <g transform={`translate(${x} ${y}) rotate(${angle})`}>
      <rect x="-25" y="-8.5" width="52" height="19" rx="4.5" fill="#0f172a" opacity="0.34" />
      <rect x="-26" y="-9.5" width="33" height="19" rx="3" fill="#e2e8f0" stroke="#ffffff" strokeWidth="1.2" />
      <line x1="-22" y1="-5" x2="3" y2="-5" stroke="#cbd5e1" strokeWidth="1" />
      <line x1="-22" y1="5" x2="3" y2="5" stroke="#cbd5e1" strokeWidth="1" />
      <rect x="7" y="-8.5" width="18" height="17" rx="3.5" fill={color} stroke="#ffffff" strokeWidth="1.3" />
      <rect x="16" y="-6.5" width="5.5" height="13" rx="1.5" fill="#1e293b" opacity="0.72" />
      <path d="M24 -6v3.5m0 5V12" stroke="#fef08a" strokeWidth="2" strokeLinecap="round" transform="translate(0 -3)" />
      {label && (
        <text
          x="-9.5"
          y="3.5"
          textAnchor="middle"
          fontSize="8.5"
          fontWeight="700"
          fill="#0f172a"
          fontFamily="system-ui, sans-serif"
        >
          {label}
        </text>
      )}
    </g>
  );
}

function Car({ x, y, color = OBJ_COLOR, label, angle = 0, braking = false }: { x: number; y: number; color?: string; label?: string; angle?: number; braking?: boolean }) {
  return (
    <g transform={`translate(${x} ${y}) rotate(${angle})`}>
      <rect x="-17" y="-7.5" width="36" height="17" rx="4.5" fill="#0f172a" opacity="0.34" />
      <rect x="-18" y="-8.5" width="36" height="17" rx="4.5" fill={color} stroke="#ffffff" strokeWidth="1.3" />
      <rect x="-8" y="-6" width="16" height="12" rx="2.5" fill="#1e293b" opacity="0.45" />
      <path d="M16 -5.5v3m0 5v3" stroke="#fef08a" strokeWidth="2" strokeLinecap="round" />
      {braking && (
        <>
          <path d="M-19 -6v4m0 4v4" stroke="#fca5a5" strokeWidth="3.2" strokeLinecap="round" />
          <path d="M-24 -7l-4 7 4 7" fill="none" stroke="#f87171" strokeWidth="2" strokeLinecap="round" strokeLinejoin="round" />
        </>
      )}
      {label && (
        <text
          x="0"
          y="3"
          textAnchor="middle"
          fontSize="8"
          fontWeight="700"
          fill="#ffffff"
          fontFamily="system-ui, sans-serif"
        >
          {label}
        </text>
      )}
    </g>
  );
}

function Cone({ x, y }: { x: number; y: number }) {
  return (
    <g transform={`translate(${x} ${y})`}>
      <circle r="5.5" fill="#f97316" stroke="#ffffff" strokeWidth="1.6" />
      <circle r="2.1" fill="#ffffff" />
    </g>
  );
}

function Tag({ x, y, text, bg = '#0f172a', fg = '#f8fafc' }: { x: number; y: number; text: string; bg?: string; fg?: string }) {
  const width = Math.max(30, text.length * 9.5 + 10);
  return (
    <g transform={`translate(${x} ${y})`}>
      <rect x={-width / 2} y="-8" width={width} height="15" rx="7.5" fill={bg} opacity="0.88" />
      <text x="0" y="2.5" textAnchor="middle" fontSize="8.5" fontWeight="650" fill={fg} fontFamily="system-ui, sans-serif">
        {text}
      </text>
    </g>
  );
}

export function TemplateDiagram({ id }: { id: FmeaTemplateId }) {
  const tealArrow = `arr-teal-${id}`;
  const orangeArrow = `arr-orange-${id}`;
  const redArrow = `arr-red-${id}`;
  const isRamp = id === 'ramp_merge';

  return (
    <svg viewBox="0 0 320 116" className="template-diagram-svg" aria-hidden="true">
      <defs>
        <marker id={tealArrow} markerWidth="6" markerHeight="6" refX="4.8" refY="3" orient="auto">
          <path d="M0 0.6 L5.6 3 L0 5.4 Z" fill="#5eead4" />
        </marker>
        <marker id={orangeArrow} markerWidth="6" markerHeight="6" refX="4.8" refY="3" orient="auto">
          <path d="M0 0.6 L5.6 3 L0 5.4 Z" fill="#fdba74" />
        </marker>
        <marker id={redArrow} markerWidth="6" markerHeight="6" refX="4.8" refY="3" orient="auto">
          <path d="M0 0.6 L5.6 3 L0 5.4 Z" fill="#fca5a5" />
        </marker>
      </defs>

      {/* Road shoulders & asphalt */}
      <rect width="320" height="116" fill="#dce7e2" />
      <rect y="10" width="320" height="96" fill="#3b4c60" />

      {/* Ramp geometry for ramp_merge */}
      {isRamp && (
        <>
          <path d="M96 122 Q136 74 206 74" fill="none" stroke="#3b4c60" strokeWidth="32" />
          <path d="M84 122 Q126 68 202 68" fill="none" stroke="#e2e8f0" strokeWidth="1.5" strokeDasharray="6 5" opacity="0.65" />
        </>
      )}

      {/* Outer solid borders */}
      <line x1="0" y1="13" x2="320" y2="13" stroke="#fef9c3" strokeWidth="1.8" />
      <line x1="0" y1="103" x2={isRamp ? '84' : '320'} y2="103" stroke="#fef9c3" strokeWidth="1.8" />
      {isRamp && <line x1="158" y1="103" x2="320" y2="103" stroke="#fef9c3" strokeWidth="1.8" />}

      {/* 3-lane dashed dividers (lanes centered at y=28, 58, 88) */}
      <line x1="0" y1="43" x2="320" y2="43" stroke="#cbd5e1" strokeWidth="1.3" strokeDasharray="14 12" opacity="0.85" />
      <line x1="0" y1="73" x2="320" y2="73" stroke="#cbd5e1" strokeWidth="1.3" strokeDasharray="14 12" opacity="0.85" />

      {/* Subtle forward lane direction hints */}
      <path d="M22 28h12m-4-3.5 4 3.5-4 3.5M284 88h12m-4-3.5 4 3.5-4 3.5" stroke="#94a3b8" strokeWidth="1.2" fill="none" strokeLinecap="round" strokeLinejoin="round" opacity="0.7" />

      {/* Per-template scenario graphics */}
      {id === 'platoon_lead_lane_change' && (
        <>
          <path d="M188 58 C222 58 218 28 268 28" fill="none" stroke="#5eead4" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${tealArrow})`} />
          <path d="M108 28 H164" fill="none" stroke="#fdba74" strokeWidth="2.4" strokeDasharray="4 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={58} y={58} color={EGO_COLOR} label="自车" />
          <Truck x={170} y={58} color={LEAD_COLOR} label="领航" />
          <Car x={96} y={28} label="邻车" />
          <Tag x={242} y={88} text="领航换道 / 间隙变化" bg="#0f766e" />
        </>
      )}

      {id === 'platoon_lane_change_merge' && (
        <>
          <path d="M232 58 C258 58 258 28 294 28" fill="none" stroke="#5eead4" strokeWidth="2.6" strokeDasharray="5 3" markerEnd={`url(#${tealArrow})`} />
          <path d="M98 88 C142 88 148 58 196 58" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={56} y={58} color={EGO_COLOR} label="自车" />
          <Truck x={224} y={58} color={LEAD_COLOR} label="领航" />
          <Car x={86} y={88} label="侧后" />
          <Tag x={154} y={24} text="领航换道 + 侧后汇入" bg="#9a3412" />
        </>
      )}

      {id === 'adjacent_cut_in' && (
        <>
          <path d="M138 28 C184 28 182 58 232 58" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={58} y={58} color={EGO_COLOR} label="自车" />
          <Car x={126} y={28} label="切入" />
          <Truck x={274} y={58} color={LEAD_COLOR} label="领航" />
          <Tag x={174} y={88} text="邻车切入自车道" bg="#c2410c" />
        </>
      )}

      {id === 'lead_hard_brake' && (
        <>
          <line x1="94" y1="58" x2="174" y2="58" stroke="#fca5a5" strokeWidth="2.2" strokeDasharray="4 4" markerEnd={`url(#${redArrow})`} />
          <Truck x={58} y={58} color={EGO_COLOR} label="自车" />
          <Car x={212} y={58} color={WARN_COLOR} label="急刹" braking />
          <Tag x={214} y={26} text="同道前车急减速" bg="#b91c1c" />
        </>
      )}

      {id === 'workzone_borrow' && (
        <>
          <path d="M86 58 C122 58 118 28 158 28 H254 C276 28 278 58 298 58" fill="none" stroke="#5eead4" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${tealArrow})`} />
          <Truck x={54} y={58} color={EGO_COLOR} label="自车" />
          {[142, 164, 186, 208, 230, 252].map(cx => <Cone key={cx} x={cx} y={58} />)}
          <Tag x={197} y={88} text="施工锥桶占道 · 借道绕行" bg="#b45309" />
        </>
      )}

      {id === 'workzone_narrow_corridor' && (
        <>
          <path d="M88 58 H292" fill="none" stroke="#5eead4" strokeWidth="2.6" strokeDasharray="5 3" markerEnd={`url(#${tealArrow})`} />
          <Truck x={54} y={58} color={EGO_COLOR} label="自车" />
          {[0, 1, 2, 3, 4, 5].map(idx => (
            <g key={idx}>
              <Cone x={136 + idx * 24} y={39 + idx * 1.5} />
              <Cone x={136 + idx * 24} y={77 - idx * 1.5} />
            </g>
          ))}
          <Tag x={208} y={20} text="对称收窄通道 3.4→2.8m" bg="#b45309" />
        </>
      )}

      {id === 'trailer_side_interaction' && (
        <>
          <path d="M136 28 L234 40" fill="none" stroke="#fdba74" strokeWidth="2.6" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={118} y={58} color={EGO_COLOR} label="带挂" />
          <Car x={122} y={28} label="贴近" angle={5} />
          <Truck x={268} y={58} color={LEAD_COLOR} label="领航" />
          <Tag x={170} y={88} text="满载并行 · 侧向贴近/驶离" bg="#c2410c" />
        </>
      )}

      {id === 'platoon_follow' && (
        <>
          <line x1="92" y1="58" x2="220" y2="58" stroke="#5eead4" strokeWidth="2.6" strokeDasharray="6 4" markerEnd={`url(#${tealArrow})`} />
          <Truck x={58} y={58} color={EGO_COLOR} label="自车" />
          <Truck x={256} y={58} color={LEAD_COLOR} label="领航" />
          <Tag x={156} y={26} text="编队定距跟车 · 领航调速" bg="#0f766e" />
        </>
      )}

      {id === 'ramp_merge' && (
        <>
          <path d="M126 98 Q158 58 232 58" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <path d="M88 58 H168" fill="none" stroke="#5eead4" strokeWidth="2" strokeDasharray="4 4" opacity="0.7" />
          <Truck x={56} y={58} color={EGO_COLOR} label="自车" />
          <Car x={122} y={96} label="汇入" angle={-34} />
          <Tag x={224} y={26} text="OSM 匝道等待并汇入主路" bg="#c2410c" />
        </>
      )}

      {id === 'lead_cut_out' && (
        <>
          <path d="M142 58 C182 58 184 28 232 28" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={54} y={58} color={EGO_COLOR} label="自车" />
          <Car x={136} y={58} label="前车" />
          <Car x={258} y={58} color={WARN_COLOR} label="静止" />
          <Tag x={200} y={88} text="前车切出暴露前方静止车" bg="#b91c1c" />
        </>
      )}

      {id === 'static_obstacle' && (
        <>
          <line x1="94" y1="58" x2="210" y2="58" stroke="#fca5a5" strokeWidth="2.2" strokeDasharray="5 4" markerEnd={`url(#${redArrow})`} />
          <Truck x={58} y={58} color={EGO_COLOR} label="自车" />
          <Car x={242} y={58} color={WARN_COLOR} label="静止" />
          <Tag x={182} y={26} text="同车道 / 侵占静止障碍物" bg="#b91c1c" />
        </>
      )}

      {id === 'pedestrian_crossing' && (
        <>
          {/* Crosswalk stripes */}
          {[22, 34, 46, 58, 70, 82, 94].map(y => (
            <rect key={y} x="190" y={y - 3} width="26" height="5" rx="1" fill="#e2e8f0" opacity="0.28" />
          ))}
          <path d="M203 24 V94" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={64} y={58} color={EGO_COLOR} label="自车" />
          <g transform="translate(203 24)">
            <circle r="8.5" fill="#f59e0b" stroke="#ffffff" strokeWidth="1.8" />
            <text x="0" y="3" textAnchor="middle" fontSize="8" fontWeight="700" fill="#ffffff" fontFamily="system-ui, sans-serif">人</text>
          </g>
          <Tag x={138} y={88} text="路侧行人定时横穿" bg="#b45309" />
        </>
      )}

      {id === 'multi_vehicle_interaction' && (
        <>
          <path d="M128 28 C172 28 170 58 214 58" fill="none" stroke="#fdba74" strokeWidth="2.8" strokeDasharray="5 3" markerEnd={`url(#${orangeArrow})`} />
          <Truck x={54} y={58} color={EGO_COLOR} label="自车" />
          <Car x={118} y={28} label="切入" />
          <Car x={256} y={58} color="#ea580c" label="慢车" />
          <Tag x={176} y={88} text="前慢车 + 邻车切入组合" bg="#c2410c" />
        </>
      )}
    </svg>
  );
}
