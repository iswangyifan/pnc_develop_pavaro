import React from "react";
import ReactDOM from "react-dom/client";

import { TakeoverChartsWindow } from "./analysis/TakeoverChartsWindow";
import { isTakeoverChartsPanel } from "./analysis/takeoverChannel";
import { App } from "./App";
import "./styles.css";

ReactDOM.createRoot(document.getElementById("root")!).render(
  <React.StrictMode>
    {isTakeoverChartsPanel() ? <TakeoverChartsWindow /> : <App />}
  </React.StrictMode>,
);
