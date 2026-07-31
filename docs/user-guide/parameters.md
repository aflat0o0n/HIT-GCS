# Parameters

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The **Parameter** tab shows the vehicle's live parameter set — the same parameters
Mission Planner exposes — and lets you read, filter, edit, and write them.

> Parameters directly change how the aircraft flies. Consult the
> [ArduPilot parameter reference](https://ardupilot.org/plane/docs/parameters.html)
> before changing anything you don't recognise.

---

## Reading parameters

Press **Refresh** (`refresh_parameters`) to request the full parameter list from the
vehicle (`Bridge.param_fetch_all`). Parameters stream in and fill the table as they
arrive (`on_param_received`), and the status line reports progress like
`Parameters loaded: 950/970`. If the fetch is incomplete (a dropped packet on a noisy
link), refresh again — it retries.

Because parameter transfer shares the single telemetry connection, it is queued through
the background worker rather than opening a second connection.

---

## Filtering

Type in the filter box to narrow the table by parameter name (`_apply_param_filter`) —
handy for finding a family like `Q_`, `ARMING_`, or `BATT_` quickly.

---

## Editing and writing

Edit a value directly in the table (`_on_param_table_edited`). The GCS writes it to the
vehicle (`Bridge.param_set`) and then **reads it back to confirm**:

- on success the status shows `NAME = value (confirmed)`;
- if the vehicle holds a different value, it reports what the vehicle actually stored,
  so you always see the true on-board state rather than an optimistic echo.

The confirmed value is pushed back into the table via `param_received`.

---

## How it works underneath

| GUI action | Worker method | Engine method |
| --- | --- | --- |
| Refresh | `queue_param_refresh` | `Bridge.param_fetch_all(on_param=…)` |
| Edit a cell | `queue_param_set(name, value)` | `Bridge.param_set(name, value)` |
| (single read) | — | `Bridge.param_get(name)` |

See the [MAVLink Bridge API](../reference/mavlink-bridge-api.md) for the return shapes,
and the [REST API](../reference/rest-api.md) for the `/parameters` endpoints in the
backend variant.

---

Related: [Flight control](flight-control.md) · [Mission planning](mission-planning.md)
