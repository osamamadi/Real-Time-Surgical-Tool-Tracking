# OR live screen: data contract

The page polls `GET /api/state` about once per second. JSON:

```js
{
  "phase": "waiting" | "start" | "running" | "end",
     // waiting = no tray / empty tray, the robot keeps looking; a new run starts by itself when tools are seen
     // start   = start count (first looks, nothing moved yet); count.state = "counting"
     // running = tools leave the tray
     // end     = tray empty: result + Confirm (looks continue; if a tool reappears it goes back to running)
  "robot": { "status": "live" | "stopped" | "offline" | "safety",
             "word":   "Live" | "Stopped" | "No robot" | "Safety stop" },
  "looking": true,                // a look is being taken right now
  "age": 1.4,                     // seconds since the last camera data (server clock); null = none yet
  "stale": false,                 // server's view: age > 10 s or no data yet
  "updated": "14:03:22",          // clock time of the last camera data; null if none
  "image": null,                  // later: URL of the live camera image. null = black panel
  "count": { "on_tray": 2, "out": 1, "kit": 3,
             "state": "ok" | "check" | "missing" | "counting" } | null,    // null in "waiting"
  "next": "Scissors" | null,      // tool name only
  "kit": [ { "name": "Scissors", "count": 1,
             "status": "on_tray" | "next" | "out" | "check" | "missing" | "pending" } ],
             // pending = before the start count is done
  "checks": [ { "id": "t3", "name": "Round box", "question": "Still on the tray?",
                "answers": [ {"id": "present", "label": "Still there"},
                             {"id": "removed", "label": "Taken out"},
                             {"id": "nothing", "label": "Nothing there"} ] } ],   // "nothing" only on some checks
  "end": { "counted": 3, "total": 3, "ok": true, "problems": 0,
           "rows": [ { "name": "Scissors", "in_kit": 1, "counted": 1,
                       "how": "robot" | "staff" | "both" | "none", "ok": true } ] } | null,  // only in "end"
  "saved": { "by": "RN", "ok": true, "ago": 2.1 } | null,    // the last Confirm, for ~6 s; then null

  // removal priority (17 Nov evening)
  "manual": true,                 // real robot: looks only after a button press + countdown
  "press": { "kind": "look" | "removed", "left": 2.4, "n": 3 } | null,   // the "Hands out of the tray" countdown
  "arm_moving": false,            // a look is running: show "Arm moves to camera pose"
  "can_press": true,
  "picture": { "state": "live" | "off_pose" | "paused" | "none", "word": "Live" },
  "map": { "tray": {...}, "next": 3, "look": 4,
           "tools": [ { "id", "name", "x", "y", "angle", "kind", "length", "width", "diameter", "ring",
                        "state": "next" | "waiting" | "removed" | "unsure" | "lost", "order": 1 } ] } | null,
  "why": { "next": { "kind": "remove" | "look" | "done", "id", "name", "reason" },
           "ranking": [ { "rank", "id", "name", "cost", "action", "why" } ], "waiting": [ { "id", "why" } ],
           "pairs": [ { "top", "bottom", "p", "sure", "lock", "text" } ], "tie": "fewest contacts" | null,
           "low": "LOW CONFIDENCE: ..." | null, "notes": [ { "level": "ok" | "disagree" | "unsure", "text" } ],
           "look": 4 } | null,
  "choices": [ { "id": 3, "name": "stick" } ], "default": 3,
  "overlay": { "H": [[...],[...],[...]], "image": [853, 480] } | null    // only with a calibration AND at the camera pose
}
```

Staleness on the client: `ageNow = state.age + (Date.now() - fetchedAt) / 1000`. The screen is stale when
`ageNow > 10`, or `state.age === null`, or the fetch itself fails (keep the last values, dim them, show "updated
<state.updated>").

Buttons:
- `POST /api/answer  {"id": "<check id>", "answer": "present" | "removed" | "nothing"}`  -> `{"ok": bool, "error": str}`
- `POST /api/confirm {"who": "<initials>", "force": false}` -> `{"ok": true}`; or `{"ok": false, "error": "problems"}`
  = the count does not add up: show it, the second press sends `"force": true`; any other error text is short.

- `POST /api/press {"kind": "look" | "removed", "id": <track id or null>}` -> starts the countdown (robot only)
- `POST /api/cancel {}` -> stops the countdown; nothing is sent to the robot

No other button on this screen (no start, pause, auto-look, label, kit link).
