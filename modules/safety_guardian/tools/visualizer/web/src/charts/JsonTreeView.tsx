import { ChevronDown, ChevronRight } from "lucide-react";
import { useState } from "react";

import {
  JSON_TREE_LONG_STRING_THRESHOLD,
  formatJsonScalar,
  isExpandableJsonValue,
  jsonNodeLabel,
  jsonValueKind,
  shouldDefaultExpand,
  truncateJsonString,
} from "./jsonTreeViewUtils";

interface JsonTreeViewProps {
  value: unknown;
  rootLabel?: string;
}

interface JsonTreeNodeProps {
  nodeKey: string | number;
  path: string;
  value: unknown;
  depth: number;
  expandedPaths: Set<string>;
  expandedStrings: Set<string>;
  onTogglePath: (path: string) => void;
  onToggleString: (path: string) => void;
}

function JsonTreeLeaf({
  nodeKey,
  path,
  value,
  expandedStrings,
  onToggleString,
}: {
  nodeKey: string | number;
  path: string;
  value: unknown;
  expandedStrings: Set<string>;
  onToggleString: (path: string) => void;
}): JSX.Element {
  const kind = jsonValueKind(value);
  const rawText = formatJsonScalar(value);
  const isLongString =
    kind === "string" && rawText.length > JSON_TREE_LONG_STRING_THRESHOLD;
  const stringExpanded = expandedStrings.has(path);
  const displayText =
    isLongString && !stringExpanded
      ? truncateJsonString(rawText, JSON_TREE_LONG_STRING_THRESHOLD)
      : rawText;

  return (
    <div className="json-tree-row json-tree-leaf">
      <span className="json-tree-key">{String(nodeKey)}</span>
      <button
        className={`json-tree-value json-tree-value-${kind}${isLongString ? " json-tree-value-expandable" : ""}`}
        disabled={!isLongString}
        onClick={() => {
          if (isLongString) {
            onToggleString(path);
          }
        }}
        title={isLongString ? "click to expand/collapse string" : undefined}
        type="button"
      >
        {displayText}
      </button>
    </div>
  );
}

function JsonTreeNode({
  nodeKey,
  path,
  value,
  depth,
  expandedPaths,
  expandedStrings,
  onTogglePath,
  onToggleString,
}: JsonTreeNodeProps): JSX.Element {
  const expandable = isExpandableJsonValue(value);
  const expanded = expandedPaths.has(path);
  const label = jsonNodeLabel(nodeKey, value);

  if (!expandable) {
    return (
      <JsonTreeLeaf
        expandedStrings={expandedStrings}
        nodeKey={nodeKey}
        onToggleString={onToggleString}
        path={path}
        value={value}
      />
    );
  }

  const entries = Array.isArray(value)
    ? value.map((item, index) => [index, item] as const)
    : Object.entries(value as Record<string, unknown>);

  return (
    <div className="json-tree-node">
      <button
        className="json-tree-row json-tree-branch"
        onClick={() => onTogglePath(path)}
        type="button"
      >
        <span className="json-tree-chevron" aria-hidden="true">
          {expanded ? <ChevronDown size={14} /> : <ChevronRight size={14} />}
        </span>
        <span className="json-tree-key">{label}</span>
      </button>
      {expanded ? (
        <div className="json-tree-children">
          {entries.map(([childKey, childValue]) => {
            const childPath =
              path.length === 0 ? String(childKey) : `${path}.${String(childKey)}`;
            return (
              <JsonTreeNode
                depth={depth + 1}
                expandedPaths={expandedPaths}
                expandedStrings={expandedStrings}
                key={childPath}
                nodeKey={childKey}
                onTogglePath={onTogglePath}
                onToggleString={onToggleString}
                path={childPath}
                value={childValue}
              />
            );
          })}
        </div>
      ) : null}
    </div>
  );
}

function buildInitialExpandedPaths(value: unknown): Set<string> {
  const paths = new Set<string>([""]);
  const visit = (current: unknown, path: string, depth: number) => {
    if (!isExpandableJsonValue(current) || !shouldDefaultExpand(depth, current)) {
      return;
    }
    if (path.length > 0) {
      paths.add(path);
    }
    if (Array.isArray(current)) {
      current.forEach((item, index) => {
        const childPath = path.length === 0 ? String(index) : `${path}.${index}`;
        visit(item, childPath, depth + 1);
      });
      return;
    }
    Object.entries(current as Record<string, unknown>).forEach(([key, child]) => {
      const childPath = path.length === 0 ? key : `${path}.${key}`;
      visit(child, childPath, depth + 1);
    });
  };
  visit(value, "", 0);
  return paths;
}

function buildAllExpandedPaths(value: unknown): Set<string> {
  const paths = new Set<string>([""]);
  const visit = (current: unknown, path: string) => {
    if (!isExpandableJsonValue(current)) {
      return;
    }
    if (path.length > 0) {
      paths.add(path);
    }
    if (Array.isArray(current)) {
      current.forEach((item, index) => {
        visit(item, path.length === 0 ? String(index) : `${path}.${index}`);
      });
      return;
    }
    Object.entries(current as Record<string, unknown>).forEach(([key, child]) => {
      visit(child, path.length === 0 ? key : `${path}.${key}`);
    });
  };
  visit(value, "");
  return paths;
}

export function JsonTreeView({
  value,
  rootLabel = "frame",
}: JsonTreeViewProps): JSX.Element {
  const [expandedPaths, setExpandedPaths] = useState<Set<string>>(() =>
    buildInitialExpandedPaths(value),
  );
  const [expandedStrings, setExpandedStrings] = useState<Set<string>>(
    () => new Set(),
  );

  // Keep expand/collapse state across frame changes during playback. Reset only
  // via Expand all / Collapse all (or remount when a new log is loaded).

  const togglePath = (path: string) => {
    setExpandedPaths((previous) => {
      const next = new Set(previous);
      if (next.has(path)) {
        next.delete(path);
      } else {
        next.add(path);
      }
      return next;
    });
  };

  const toggleString = (path: string) => {
    setExpandedStrings((previous) => {
      const next = new Set(previous);
      if (next.has(path)) {
        next.delete(path);
      } else {
        next.add(path);
      }
      return next;
    });
  };

  return (
    <div className="json-tree-view">
      <div className="json-tree-toolbar">
        <button
          onClick={() => {
            setExpandedPaths(buildAllExpandedPaths(value));
            setExpandedStrings(new Set());
          }}
          type="button"
        >
          Expand all
        </button>
        <button
          onClick={() => {
            setExpandedPaths(new Set([""]));
            setExpandedStrings(new Set());
          }}
          type="button"
        >
          Collapse all
        </button>
      </div>
      <JsonTreeNode
        depth={0}
        expandedPaths={expandedPaths}
        expandedStrings={expandedStrings}
        nodeKey={rootLabel}
        onTogglePath={togglePath}
        onToggleString={toggleString}
        path=""
        value={value}
      />
    </div>
  );
}
