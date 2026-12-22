# KAIST Kart records

Lap records for [KAIST Kart](https://changgeonkang.github.io/kaistcart/) and
[KAIST Kart 2](https://changgeonkang.github.io/kaistcart2/).

1. The game asks `relay/` for a signed start time and records the controls of a lap.
2. At the finish it submits them once. The relay adds the lap to `queue/`, and the
   game lists it as *Verifying…*.
3. The `Verify laps` action re-drives the lap with the game's own physics
   (`engines/`), writes `results/<run>.json` and rebuilds `boards/`. A lap that
   does not replay is dropped from the board.

`boards/` is derived. Rebuild it with `node verifier/process-queue.mjs --boards`.
Older records without a replay can be listed in `legacy/<game>.json` as
`[{"name", "timeMs", "finishedAt"}]`.

The replay state is compared every half second, which tolerates the tiny rounding
differences between browsers. `verifier/replay-state.js` must stay identical to
`js/replay-state.js` in both games. When a game's physics or course changes,
regenerate its engine with the game project's `replay-engine/stage.mjs`.

## Relay

A Cloudflare Worker, the only place that holds a GitHub token. The token needs
**Contents: read and write** on this repository only.

    cd relay
    npx wrangler login
    npx wrangler deploy
    npx wrangler secret put GITHUB_TOKEN

Tests: `npm test` (Node 22 or later).
