import {
  ArrowLeft,
  Check,
  ChevronDown,
  ChevronRight,
  Search,
} from "lucide-react";
import { useMemo, useState } from "react";

import {
  CustomPlotFieldCatalogProgress,
  CustomPlotFieldDescriptor,
  applyCustomPlotArrayIndices,
  customPlotArrayIndices,
  customPlotRootOrder,
  customPlotTemplateFromPath,
  searchCustomPlotFields,
} from "./customPlotFieldCatalog";

interface Props {
  activePath: string;
  fields: CustomPlotFieldDescriptor[];
  indexing: boolean;
  onCancel: () => void;
  onSelect: (field: CustomPlotFieldDescriptor, path: string) => void;
  progress: CustomPlotFieldCatalogProgress;
}

function availabilityText(field: CustomPlotFieldDescriptor): string {
  if (field.totalFrames === 0 || field.frameCount === 0) {
    return "当前日志未出现";
  }
  const percent = Math.round((field.frameCount / field.totalFrames) * 100);
  return `${field.frameCount}/${field.totalFrames} 帧 · ${percent}%`;
}

function FieldRow({
  field,
  onChoose,
}: {
  field: CustomPlotFieldDescriptor;
  onChoose: (field: CustomPlotFieldDescriptor) => void;
}): JSX.Element {
  return (
    <button className="custom-field-row" onClick={() => onChoose(field)} type="button">
      <div className="custom-field-row-main">
        <strong title={field.label}>{field.label}</strong>
        <code title={field.templatePath}>{field.templatePath}</code>
      </div>
      <div className="custom-field-row-meta">
        <small>{availabilityText(field)}</small>
        {field.unit.length === 0 ? null : <span>{field.unit}</span>}
      </div>
    </button>
  );
}

export function CustomPlotFieldPicker({
  activePath,
  fields,
  indexing,
  onCancel,
  onSelect,
  progress,
}: Props): JSX.Element {
  const [query, setQuery] = useState("");
  const [expandedRoots, setExpandedRoots] = useState<Set<string>>(() => new Set());
  const [pendingField, setPendingField] = useState<CustomPlotFieldDescriptor | null>(null);
  const [arrayIndices, setArrayIndices] = useState<number[]>([]);
  const commonFields = useMemo(
    () => fields.filter((field) => field.commonOrder != null).sort(
      (left, right) => Number(left.commonOrder) - Number(right.commonOrder),
    ),
    [fields],
  );
  const searchResults = useMemo(
    () => searchCustomPlotFields(fields, query),
    [fields, query],
  );
  const rootGroups = useMemo(() => {
    const groups = new Map<string, CustomPlotFieldDescriptor[]>();
    fields.forEach((field) => {
      const group = groups.get(field.root) ?? [];
      group.push(field);
      groups.set(field.root, group);
    });
    return Array.from(groups.entries()).sort(
      ([left], [right]) => customPlotRootOrder(left) - customPlotRootOrder(right),
    );
  }, [fields]);

  const chooseField = (field: CustomPlotFieldDescriptor) => {
    if (field.arrayMaxLengths.length === 0) {
      onSelect(field, field.templatePath);
      return;
    }
    const activeTemplate = customPlotTemplateFromPath(activePath);
    const currentIndices = activeTemplate === field.templatePath
      ? customPlotArrayIndices(activePath)
      : [];
    setPendingField(field);
    setArrayIndices(field.arrayMaxLengths.map((maxLength, index) =>
      Math.min(Math.max(0, currentIndices[index] ?? 0), Math.max(0, maxLength - 1)),
    ));
  };

  const toggleRoot = (root: string) => {
    setExpandedRoots((previous) => {
      const next = new Set(previous);
      if (next.has(root)) next.delete(root);
      else next.add(root);
      return next;
    });
  };

  return (
    <div className="custom-field-picker">
      <div className="custom-field-picker-header">
        <button onClick={onCancel} title="返回曲线配置" type="button">
          <ArrowLeft size={17} />
        </button>
        <div>
          <strong>选择曲线字段</strong>
          <span>按 SafetyGuardianDebugFrame 结构浏览</span>
        </div>
      </div>
      <label className="custom-field-search">
        <Search size={15} />
        <input
          autoFocus
          onChange={(event) => setQuery(event.target.value)}
          placeholder="搜索中文名称、字段路径或单位"
          value={query}
        />
      </label>
      {indexing ? (
        <div className="custom-field-index-progress">
          <span>
            正在索引全日志字段 {progress.processedFrames}/{progress.totalFrames} 帧
          </span>
          <progress max={Math.max(1, progress.totalFrames)} value={progress.processedFrames} />
        </div>
      ) : (
        <div className="custom-field-index-summary">
          共 {fields.length} 个可绘制字段模板
        </div>
      )}
      {pendingField == null ? null : (
        <div className="custom-field-array-editor">
          <div>
            <strong>{pendingField.label}</strong>
            <code>{pendingField.templatePath}</code>
          </div>
          <div className="custom-field-array-indices">
            {pendingField.arrayMaxLengths.map((maxLength, index) => (
              <label key={`${pendingField.templatePath}-${index}`}>
                <span>数组 {index + 1}</span>
                <input
                  max={Math.max(0, maxLength - 1)}
                  min={0}
                  onChange={(event) =>
                    setArrayIndices((previous) => previous.map((value, valueIndex) =>
                      valueIndex === index
                        ? Math.min(
                            Math.max(0, Number.parseInt(event.target.value, 10) || 0),
                            Math.max(0, maxLength - 1),
                          )
                        : value,
                    ))
                  }
                  type="number"
                  value={arrayIndices[index] ?? 0}
                />
                <small>0-{Math.max(0, maxLength - 1)}</small>
              </label>
            ))}
          </div>
          <div className="custom-field-array-preview">
            <code>{applyCustomPlotArrayIndices(pendingField.templatePath, arrayIndices)}</code>
            <button
              onClick={() =>
                onSelect(
                  pendingField,
                  applyCustomPlotArrayIndices(pendingField.templatePath, arrayIndices),
                )
              }
              type="button"
            >
              <Check size={15} />
              <span>使用字段</span>
            </button>
          </div>
        </div>
      )}
      <div className="custom-field-results">
        {query.trim().length > 0 ? (
          <section className="custom-field-section">
            <div className="custom-field-section-title">搜索结果 · {searchResults.length}</div>
            {searchResults.length === 0 ? (
              <div className="custom-field-no-results">没有匹配的可绘制字段</div>
            ) : (
              searchResults.map((field) => (
                <FieldRow field={field} key={field.templatePath} onChoose={chooseField} />
              ))
            )}
          </section>
        ) : (
          <>
            <section className="custom-field-section">
              <div className="custom-field-section-title">常用字段</div>
              {commonFields.map((field) => (
                <FieldRow field={field} key={`common-${field.templatePath}`} onChoose={chooseField} />
              ))}
            </section>
            <section className="custom-field-section">
              <div className="custom-field-section-title">Frame 结构</div>
              <div className="custom-field-root-list">
                {rootGroups.map(([root, rootFields]) => {
                  const expanded = expandedRoots.has(root);
                  return (
                    <div className="custom-field-root" key={root}>
                      <button
                        className="custom-field-root-toggle"
                        onClick={() => toggleRoot(root)}
                        type="button"
                      >
                        {expanded ? <ChevronDown size={15} /> : <ChevronRight size={15} />}
                        <span>{rootFields[0].rootLabel}</span>
                        <small>{rootFields.length}</small>
                      </button>
                      {expanded ? rootFields.map((field) => (
                        <FieldRow field={field} key={field.templatePath} onChoose={chooseField} />
                      )) : null}
                    </div>
                  );
                })}
              </div>
            </section>
          </>
        )}
      </div>
    </div>
  );
}
