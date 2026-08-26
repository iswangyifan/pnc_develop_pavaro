export type JsonValue =
  | null
  | boolean
  | number
  | string
  | JsonValue[]
  | { [key: string]: JsonValue };

export const JSON_TREE_LARGE_ARRAY_THRESHOLD = 8;
export const JSON_TREE_LONG_STRING_THRESHOLD = 120;
export const JSON_TREE_DEFAULT_EXPAND_DEPTH = 2;

export function jsonValueKind(
  value: unknown,
): "null" | "boolean" | "number" | "string" | "array" | "object" {
  if (value === null) {
    return "null";
  }
  if (Array.isArray(value)) {
    return "array";
  }
  switch (typeof value) {
    case "boolean":
      return "boolean";
    case "number":
      return "number";
    case "string":
      return "string";
    default:
      return "object";
  }
}

export function isExpandableJsonValue(value: unknown): boolean {
  const kind = jsonValueKind(value);
  return kind === "array" || kind === "object";
}

export function jsonNodeLabel(key: string | number, value: unknown): string {
  if (typeof key === "number") {
    return `Item ${key}`;
  }
  const kind = jsonValueKind(value);
  if (kind === "array") {
    return `${key}  ·  length: ${(value as unknown[]).length}`;
  }
  if (kind === "object" && value != null) {
    return `${key}  ·  keys: ${Object.keys(value as object).length}`;
  }
  return key;
}

export function formatJsonScalar(value: unknown): string {
  const kind = jsonValueKind(value);
  if (kind === "null") {
    return "null";
  }
  if (kind === "string") {
    return JSON.stringify(value);
  }
  if (kind === "number" || kind === "boolean") {
    return String(value);
  }
  return String(value);
}

export function truncateJsonString(value: string, maxLength: number): string {
  if (value.length <= maxLength) {
    return value;
  }
  return `${value.slice(0, maxLength)}…`;
}

export function shouldDefaultExpand(depth: number, value: unknown): boolean {
  if (depth >= JSON_TREE_DEFAULT_EXPAND_DEPTH) {
    return false;
  }
  if (jsonValueKind(value) === "array") {
    return (value as unknown[]).length <= JSON_TREE_LARGE_ARRAY_THRESHOLD;
  }
  return true;
}

export function collectJsonTreePaths(
  value: unknown,
  path = "",
  output: string[] = [],
): string[] {
  if (!isExpandableJsonValue(value)) {
    return output;
  }
  if (path.length > 0) {
    output.push(path);
  }
  if (Array.isArray(value)) {
    value.forEach((item, index) => {
      const childPath = path.length === 0 ? String(index) : `${path}.${index}`;
      collectJsonTreePaths(item, childPath, output);
    });
    return output;
  }
  Object.entries(value as Record<string, unknown>).forEach(([key, child]) => {
    const childPath = path.length === 0 ? key : `${path}.${key}`;
    collectJsonTreePaths(child, childPath, output);
  });
  return output;
}
