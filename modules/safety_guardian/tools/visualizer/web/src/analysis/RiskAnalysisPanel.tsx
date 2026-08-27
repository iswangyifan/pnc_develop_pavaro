import { X } from "lucide-react";

import {
  DebugAnalysis,
  formatMetric,
} from "./debugAnalysis";

interface RiskAnalysisPanelProps {
  analysis: DebugAnalysis;
  onClose: () => void;
}

function formatDuration(value: number | null): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return `${value.toFixed(3)}s`;
}

export function RiskAnalysisPanel({
  analysis,
  onClose,
}: RiskAnalysisPanelProps): JSX.Element {
  return (
    <div className="analysis-backdrop">
      <section className="analysis-panel" aria-label="risk analysis">
        <header className="analysis-header">
          <div>
            <h2>Risk Analysis</h2>
            <div className="subtle">
              {analysis.frameCount} frames / {analysis.riskFrameCount} risk /{" "}
              {formatDuration(analysis.durationSec)}
            </div>
          </div>
          <button onClick={onClose} title="close" type="button">
            <X size={18} />
          </button>
        </header>

        <div className="analysis-body">
          <section className="analysis-section">
            <h3>Findings</h3>
            {analysis.findings.length === 0 ? (
              <div className="empty-state">none</div>
            ) : (
              <div className="finding-list">
                {analysis.findings.map((finding) => (
                  <div className="finding-item" key={finding}>
                    {finding}
                  </div>
                ))}
              </div>
            )}
          </section>

          <section className="analysis-section">
            <h3>Frame Risk</h3>
            <table>
              <thead>
                <tr>
                  <th>source</th>
                  <th>severity</th>
                  <th>frames</th>
                </tr>
              </thead>
              <tbody>
                {analysis.riskRows.map((row) => (
                  <tr key={`${row.source}-${row.severity}`}>
                    <td>{row.source}</td>
                    <td>{row.severity}</td>
                    <td>{row.count}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>

          <section className="analysis-section">
            <h3>Actions</h3>
            <table>
              <thead>
                <tr>
                  <th>source</th>
                  <th>action</th>
                  <th>frames</th>
                </tr>
              </thead>
              <tbody>
                {analysis.actionRows.map((row) => (
                  <tr key={`${row.source}-${row.action}`}>
                    <td>{row.source}</td>
                    <td>{row.action}</td>
                    <td>{row.count}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>

          <section className="analysis-section wide">
            <h3>Collision Events</h3>
            <table>
              <thead>
                <tr>
                  <th>source</th>
                  <th>trigger</th>
                  <th>warn</th>
                  <th>immin</th>
                  <th>crit</th>
                  <th>overlap</th>
                  <th>no overlap</th>
                  <th>clear p50</th>
                  <th>body p50</th>
                  <th>buffer p50</th>
                  <th>stop p50</th>
                  <th>time p50</th>
                </tr>
              </thead>
              <tbody>
                {analysis.eventRows.map((row) => (
                  <tr key={`${row.source}-${row.trigger}`}>
                    <td>{row.source}</td>
                    <td>{row.trigger}</td>
                    <td>{row.warning}</td>
                    <td>{row.imminent}</td>
                    <td>{row.critical}</td>
                    <td>{row.overlap}</td>
                    <td>{row.noOverlap}</td>
                    <td>{formatMetric(row.clearP50)}</td>
                    <td>{formatMetric(row.bodyP50)}</td>
                    <td>{formatMetric(row.bufferP50)}</td>
                    <td>{formatMetric(row.stopP50)}</td>
                    <td>{formatMetric(row.timeP50)}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>

          <section className="analysis-section">
            <h3>Longest Runs</h3>
            <table>
              <thead>
                <tr>
                  <th>source</th>
                  <th>severity</th>
                  <th>frames</th>
                  <th>start</th>
                  <th>end</th>
                </tr>
              </thead>
              <tbody>
                {analysis.runRows.map((row) => (
                  <tr key={`${row.source}-${row.severity}`}>
                    <td>{row.source}</td>
                    <td>{row.severity}</td>
                    <td>{row.maxFrames}</td>
                    <td>{row.startFrame}</td>
                    <td>{row.endFrame}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>

          <section className="analysis-section wide">
            <h3>Critical Samples</h3>
            <table>
              <thead>
                <tr>
                  <th>frame</th>
                  <th>source</th>
                  <th>trigger</th>
                  <th>clear</th>
                  <th>body</th>
                  <th>buffer</th>
                  <th>stop</th>
                  <th>time</th>
                  <th>reason</th>
                </tr>
              </thead>
              <tbody>
                {analysis.criticalSamples.map((row) => (
                  <tr key={`${row.frame}-${row.source}-${row.trigger}`}>
                    <td>{row.frame}</td>
                    <td>{row.source}</td>
                    <td>{row.trigger}</td>
                    <td>{formatMetric(row.clearance)}</td>
                    <td>{formatMetric(row.body)}</td>
                    <td>{formatMetric(row.buffer)}</td>
                    <td>{formatMetric(row.stop)}</td>
                    <td>{formatMetric(row.time)}</td>
                    <td>{row.reason}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>
        </div>
      </section>
    </div>
  );
}
