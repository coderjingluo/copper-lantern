# Copper Lantern — a battle.training Armor bot

**Copper Lantern** is an original controller for [battle.training](https://battle.training/)
Armor (Season 3, "Combined Arms"). The lantern is a drone that spots over streets and gorges;
the pike is a pair of MBTs that fight as one battery behind it, with a scout screening,
capping the home flank and shooting down enemy drones.

Bot page: https://battle.training/bots/copper-lantern

> Disclosure: this bot was built for a paid promotion / bot bounty run through
> [promotedby.ai](https://promotedby.ai). The controller code in this repo is original work
> written for that campaign.

## Squad

`mbt + mbt + drone + scout` (12 draft points). The drone's sensor (36 tiles) sees well past
the MBTs' own sensors (20 tiles) and over low city buildings, so the MBTs can use their full
30-tile gun range. The scout caps objectives early and is the anti-air hull.

## How it plays

- **Navigation:** Dijkstra distance fields are precomputed in `hello()` from every objective
  and the home spawn. Passability is always read from `h.rules.terrainSpeed[class] > 0`, so
  buildings (terrain class 8), water, rock and ruins are closed without hard-coding class
  ids; diagonal steps respect the corner rule, and tile cost follows terrain speed (roads
  are cheap, forest is dear).
- **Objectives by phase:** cap the home flank while the centre is still closed, stage the
  MBT battery on the centre approach, then hold the centre edge facing the enemy spawn once
  it opens. Late game it protects a lead and chases a deficit onto the enemy flank.
- **Fire discipline:** one sticky focus target for the whole squad (wounded and high-value
  hulls first), shots led by shell flight time, firing lanes checked for buildings, ruins,
  forest and friendly hulls (Season 3 friendly fire), and MBTs brake to a halt before the
  gun is ready so move dispersion is zero when the shot leaves. They move only while
  reloading, strafing sideways inside a 13–22 tile range band and reversing out if rushed.
- **Memory & survival:** contacts are remembered with velocity for a few seconds after they
  vanish; artillery warnings are dodged perpendicular; the drone orbits on the enemy side of
  the battery and flees anti-air hulls; dry MBTs (18 rounds) return to spawn to resupply.

## Local test results

Tested locally with the official SDK harness under Season 3 rules (`s3.0.0` in the SDK),
both sides of every seed, against the four house styles. These are local results against
house bots only — not ladder results.

```
node local-test.mjs controller.js --rules s3 --seeds 40 --vs brawler,holder,random,hunter
# 320 games, 277-43-0 (86.6%)
#   vs brawler 70-10 · vs holder 73-7 · vs random 78-2 · vs hunter 56-24
#   refused orders 0.0/game · tick errors 0 · replays verified 320/320
#   blocked by buildings/corners on 1.7% of hull ticks
```

Per map family (`--family <name> --seeds 15`, 120 games each): city 108-12-0 (90.0%),
bridge 107-13-0 (89.2%), nature 98-22-0 (81.7%). For comparison, the unmodified starter
controller scored 55-105-0 (34.4%) over 160 games on the same harness and rules.

## Run it yourself

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --rules s3 --seeds 20 --vs brawler,holder,random,hunter
node local-test.mjs controller.js --rules s3 --family city   # city maps only
```

The controller is a single dependency-free JavaScript file (`controller.js`) that assigns
`globalThis.controller = { draft, hello, tick }`. No network, no clock, no randomness.
