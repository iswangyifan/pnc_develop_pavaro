# Bundled CLI Reference

Run every command through the skill runner:

```bash
scripts/ebag-reader <command> [arguments]
```

The source `.ebag` is read-only for all discovery and query commands.

## Discovery

```bash
scripts/ebag-reader info record.ebag
scripts/ebag-reader list topics record.ebag
scripts/ebag-reader list chunks record.ebag
scripts/ebag-reader list schemas record.ebag
scripts/ebag-reader schema record.ebag /topic/name
```

`info` returns JSON by default. `schema` returns field paths, protobuf types,
and repeated-field markers; use it before building a projection.

## Targeted Extraction

```bash
scripts/ebag-reader query record.ebag \
  --topic /topic/name \
  --fields speed,header.timestamp_p \
  --where 'speed > 20' \
  --start-ns 1779186982000000000 \
  --end-ns 1779186983000000000 \
  --limit 20 \
  --max-bytes 4096
```

`query` requires one or more `--topic` values and `--fields`. Topics may be
repeated or provided with `--topics a,b`. The result defaults to compact JSON
rows with `columns`, `rows`, `returned_count`, `skipped_count`, `truncated`,
and `next_cursor`.

- `--format rows|jsonl` selects compact rows or one JSON object per message.
- `--where` supports nested paths, `== != < <= > >=`, `&&`, `||`, `!`, and
  parentheses. Quote string or enum values.
- `--cursor N` resumes at global message index `N`.
- `--every N` deterministically samples each Nth global message index.
- `--limit N` and `--max-bytes N` bound output. `--all` removes the record
  limit but does not remove the byte budget.
- Time uses Unix nanoseconds; `--start-ns` is inclusive and `--end-ns` is
  exclusive.

Use `cat` to return decoded full messages as NDJSON:

```bash
scripts/ebag-reader cat record.ebag --topic /topic/name --limit 10
```

## Analysis

```bash
scripts/ebag-reader stats record.ebag \
  --topic /topic/name --fields speed,gearbox_actual

scripts/ebag-reader changes record.ebag \
  --topic /topic/name --fields gearbox_actual,epb_status
```

`stats` aggregates numeric, boolean, and enum fields. It returns min, max,
mean, p50, and p95, using a deterministic bounded sample above 10,000 values.
`changes` emits the first message and later messages where one or more selected
fields changed. Both accept topic, time, cursor, and limit filters; `changes`
also accepts `--where`.

## Export And Conversion

These operations write to the supplied destination. Use only with explicit
user authorization for that output path.

```bash
scripts/ebag-reader record.ebag --json-dir ./json_dump
scripts/ebag-reader record.ebag --to-mcap output.mcap
```

The legacy mode also supports topic hex dumps, `--parse` protobuf text output,
and `--json` NDJSON output. Run `scripts/ebag-reader --help` for its complete
usage text.
