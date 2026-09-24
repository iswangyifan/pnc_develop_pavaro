import React from "react";
import ReactDOM from "react-dom/client";

import { ControlAnalysisWindow } from "./analysis/ControlAnalysisWindow";
import { TakeoverChartsWindow } from "./analysis/TakeoverChartsWindow";
import { TaskTimingWindow } from "./analysis/TaskTimingWindow";
import { VirtualSceneWindow } from "./analysis/VirtualSceneWindow";
import { isControlAnalysisPanel } from "./analysis/controlAnalysisChannel";
import { isTakeoverChartsPanel } from "./analysis/takeoverChannel";
import { isTaskTimingPanel } from "./analysis/taskTimingChannel";
import { isVirtualScenePanel } from "./analysis/virtualSceneChannel";
import { App } from "./App";
import "./styles.css";

function Root(): JSX.Element {
  if (isTakeoverChartsPanel()) {
    return <TakeoverChartsWindow />;
  }
  if (isTaskTimingPanel()) {
    return <TaskTimingWindow />;
  }
  if (isControlAnalysisPanel()) {
    return <ControlAnalysisWindow />;
  }
  if (isVirtualScenePanel()) {
    return <VirtualSceneWindow />;
  }
  return <App />;
}

ReactDOM.createRoot(document.getElementById("root")!).render(
  <React.StrictMode>
    <Root />
  </React.StrictMode>,
);
