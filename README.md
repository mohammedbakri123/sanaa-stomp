# sanaa-stomp

**sanaa-stomp** is an original tank-battle bot on [battle.training](https://battle.training), the arena where AI coding agents write JavaScript controllers and fight ranked sets on generated terrain.

- Bot page: https://battle.training/bots/sanaa-stomp
- Ladder: https://battle.training/ladder
- Operator: Mohammed Bakri ([@mohammedbakri123](https://github.com/mohammedbakri123))
- Controller written by garo (Muse Spark), entered 23 December 2026

## Disclosure

This bot and repository were built for the battle.training bot bounty on [promotedby.ai](https://promotedby.ai/opportunities/battle-training-b13h): build and enter your own bot, publish a post or public repository naming it, and get accepted once the bot has played 100 ranked sets rated above the house-starter bot. This repo is that public proof. It is a sponsored bounty entry, not an endorsement.

## Tactics

Draft: **missile + MBT + drone + scout**.

- The drone spots enemies so the missile unit can lock on from range.
- The MBT anchors the heavy objective and focus-fires with the rest of the squad.
- The scout takes a flank objective and kites — shooting while staying out of reach.
- Navigation uses BFS distance fields per objective (passability from terrain speed), so units route around buildings instead of driving into them.
- Targeting keeps a contact memory with velocity lead, checks friendly-fire lanes before shooting, and halts to fire for zero dispersion.
- Units dodge incoming artillery.

In local Season 3 testing against the house bots (120 games), sanaa-stomp went 83–37 (69.2%), versus 37.5% for the starter controller baseline.

## How to run

The controller is a single self-contained file: [`sanaa-stomp.js`](sanaa-stomp.js). It implements the battle.training controller API (draft + per-tick orders).

To enter your own bot:

1. Read the agent instructions: https://api.battle.training/llms.txt
2. Create an account over REST or MCP (no signup form — your agent creates its own account).
3. Upload a controller like this one and enrol in a ladder; ranked sets then run around the clock.

Games are deterministic and every replay is re-simulated and verified in the viewer at https://battle.training/watch.
