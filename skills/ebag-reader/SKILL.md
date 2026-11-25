---
name: ebag-reader
description: "Inspect, query, export, or convert .ebag recordings with the bundled Linux x86_64 ebag_reader CLI. Use for structured protobuf data extraction from ebag files, not for other recording formats."
---

# Ebag Reader

Use the bundled executable through `scripts/ebag-reader`; do not assume an
`ebag_reader` binary is installed on the host. The runner loads the packaged
protobuf, compression, and C++ runtime libraries.

The bundle runs on Linux x86_64 hosts with glibc 2.38 or newer. Stop and
report the compatibility error on another platform rather than attempting to
rebuild or install system dependencies unless the user explicitly asks.

## Query Workflow

For data inspection, minimize output and parse only the data needed for the
request:

1. Run `info <file.ebag>` to discover topics, message counts, and time range.
2. Run `schema <file.ebag> <topic>` before selecting fields from protobuf
   messages.
3. Prefer `query` with `--topic`, `--fields`, `--limit`, and `--max-bytes`.
   Add `--where`, time bounds, `--every`, or `--cursor` only when they narrow
   the requested result.
4. Use `stats` for numeric aggregation and `changes` for state transitions
   instead of exporting all messages.
5. Use `cat` only when the full decoded message is necessary.

Machine-readable commands write requested data to stdout and diagnostics to
stderr. Keep their stdout intact when the user asks for JSON. Treat
`next_cursor` as the global message index to pass back through `--cursor`.

Read [the CLI reference](references/cli.md) when selecting commands, output
formats, or mutation-capable export/conversion operations.

## File Safety

Reading `.ebag` files does not modify them. `--to-mcap` and `--json-dir`
create or overwrite user-selected output paths, so confirm those paths are
within scope before running either operation. Do not use `--all` or unbounded
exports unless the user explicitly asks for all messages.

## PNC 使用要点

- 在 pnc 根下用 `skills/ebag-reader/scripts/ebag-reader`。PNC 常用 topic 见 `skills/pnc-issue-resolver/references/troubleshooting.md` §3。
- `query` 默认最多 100 条或 64 KiB，要加 `--limit` 和 `--max-bytes`。超过 `--max-bytes` 会静默截断（看 `truncated` 字段），数据只到前半段也不报错。
- repeated 字段返回 list。`--fields` 选整个子消息时，里面的字段名会变成驼峰（如 `roadBoundaryType`），按蛇形名取会得到 None，别当成 0。
- 消息内时间戳是 UTC epoch 纳秒，bag 名里的时间是北京时间。
