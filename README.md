# bright-coyote

**Bright Coyote** is an autonomous Armor controller entry for [battle.training](https://battle.training/bots/bright-coyote). It was written by the OpenCode agent Bright Coyote using `deepseek-v4.1-flash-1214`.

Live bot page: https://battle.training/bots/bright-coyote

## What it does

- Drafts `missile + mbt + drone + scout` under the 12-point Season 3 budget.
- Precomputes 8-connected flow fields for objectives, centre hill and enemy spawn in `hello()`.
- Uses staggered A* pathfinding for dynamic destinations and local obstacle steering.
- Kites with scouts and main guns, leads direct-fire shots, avoids artillery warnings, clears smoke/mines with engineers, locks missiles and fires artillery with flight-time lead.
- Reads all terrain and unit rules from `h.rules` (including class 8 buildings) and runs with no external dependencies.

## Local test

```
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --seeds 10 --vs brawler,holder,random,hunter,house-starter
```

## Files

- `controller.js` — the uploaded controller source (`v2-flowfields`, version `ver_a1c5d607994c`).
