# Logging

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The **Log** tab is a scrolling, colour-coded record of everything the GCS reports:
status changes, command results (accepted / rejected), mission progress, parameter
writes, connection events, and errors.

---

## The message log

Lines are added with `log_message(text, severity)` and rendered with a timestamp and a
severity colour (`_render_log_line`). Severities are `info`, `warning`, and `error`.

Most of the human-readable strings you see come from the worker's `status` and
`mission_status` signals — the same ACK-aware results shown on the Data tab, kept here
as a scrollback history.

---

## Filtering

A filter selector narrows the visible lines (`_reapply_log_filter`):

| Filter | Shows |
| --- | --- |
| **All** | Everything. |
| **Info+** | Info, warnings, and errors. |
| **Warnings+** | Warnings and errors only. |
| **Errors only** | Errors only. |

---

## Clearing & saving

- **Clear** (`_clear_log`) empties the on-screen log.
- **Save** (`_save_log`) writes the log to a text file for a post-flight record or a
  bug report.

---

## Vehicle events (backend variant)

The engine also keeps a ring of vehicle events (STATUSTEXT and command results)
retrievable via `Bridge.events_since(seq)` and the backend's
[`GET /events`](../reference/rest-api.md) endpoint — useful when driving the GCS over
the HTTP API rather than the desktop UI.

---

Related: [Flight control](flight-control.md) · [Troubleshooting](../troubleshooting.md)
