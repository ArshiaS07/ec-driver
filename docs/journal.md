# The journal

Every call to the controller, with its times and its answer. The programs write one with `--journal calls.jsonl`, and a
program of your own with `ec::journal()` from [`ec-driver/journal.hpp`](../ec-driver/journal.hpp). It tells later what was
sent, what the controller refused, and how long it took.

The file is [JSON Lines](https://jsonlines.org): every line is a JSON object of its own. Each is written at once, so the
file is good until the last call even if the program does not end well.

```
{"format":"ec-driver calls","version":1,"started":"2026-12-25T01:14:31.326Z","started_ns":9282490802379}
{"sent_ns":9282504903189,"answered_ns":9282505813424,"method":"set_servo_status","params":{"status":1},"result":true}
{"sent_ns":9283614010366,"answered_ns":9283614940770,"method":"getTea","error":"getTea: Method not found. (-32601)"}
```

| In the first line | |
|---|---|
| `format`, `version` | always these two |
| `started`, `started_ns` | the same moment on two clocks: the time of day (UTC, RFC 3339), and the steady clock of the PC in ns |

| In every other line | |
|---|---|
| `sent_ns` | when the call went out, on the steady clock of the PC in ns |
| `answered_ns` | when its answer was there, or when nobody waited for it any longer |
| `method`, `params` | the call, as in the SDK manual. Without parameters there is no `params` |
| `result` or `error` | what the controller answered, or in words what went wrong |

A recording of `ec-record` has the times of the same clock. If both were made on one PC, and it was not restarted in
between, they can be laid side by side: when a call went out, and when the arm began to move.
