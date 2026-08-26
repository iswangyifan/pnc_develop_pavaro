import { Copy } from "lucide-react";
import { useState } from "react";

import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import { JsonTreeView } from "./JsonTreeView";

interface Props {
  frame: SafetyGuardianDebugFrame | null;
}

async function copyText(text: string): Promise<void> {
  if (navigator.clipboard?.writeText != null) {
    await navigator.clipboard.writeText(text);
    return;
  }
  const textarea = document.createElement("textarea");
  textarea.value = text;
  textarea.style.position = "fixed";
  textarea.style.opacity = "0";
  document.body.appendChild(textarea);
  textarea.select();
  document.execCommand("copy");
  document.body.removeChild(textarea);
}

export function DebugFrameRawView({ frame }: Props): JSX.Element {
  const [status, setStatus] = useState("");

  if (frame == null) {
    return <div className="custom-plot-empty">Load a debug JSONL to inspect raw frames.</div>;
  }

  const copyFrame = async () => {
    try {
      await copyText(JSON.stringify(frame));
      setStatus("Copied current frame JSON");
    } catch (error) {
      setStatus(error instanceof Error ? `Copy failed: ${error.message}` : "Copy failed");
    }
  };

  return (
    <div className="debug-raw-view">
      <div className="debug-raw-meta">
        <div className="debug-raw-meta-fields">
          <span>
            <strong>frame</strong> {frame.frame_index}
          </span>
          <span>
            <strong>time</strong>{" "}
            {frame.timestamp_sec == null ? "null" : `${frame.timestamp_sec.toFixed(3)} s`}
          </span>
          <span>
            <strong>schema</strong> {frame.schema}
          </span>
        </div>
        <button className="debug-raw-copy" onClick={() => void copyFrame()} title="copy frame json" type="button">
          <Copy size={15} />
          <span>Copy JSON</span>
        </button>
      </div>
      {status.length === 0 ? null : <div className="custom-plot-status">{status}</div>}
      <div className="debug-raw-tree">
        <JsonTreeView rootLabel="frame" value={frame} />
      </div>
    </div>
  );
}
