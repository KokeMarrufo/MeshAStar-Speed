# Phase 5 runbook (for the user)

This is how to run the Phase 5 experiments on this laptop. The plan uses about 14.8 hours of machine time:
about 5.8 hours of "day" work (it can run while you use the laptop) and about 9 hours of "night" work
(the laptop must be left alone, for example overnight, in two sessions). Details and reasons: docs/DESIGN.md 7.9.

## Before you start (every time)
- Plug the Mac into power. The runs must not be on battery.
- Keep the lid open. Closing the lid puts the Mac to sleep, and sleep stops the runs.
- Open Terminal and go to the project folder:
  `cd "/Users/jorgemarrufo/UWindsor/First Semester/Intro To AI/Final Project"`
- Always start a run with `caffeinate -s -i` in front (it keeps the Mac awake while the run is going).
- Never run the day pass and the night pass at the same time.

## Day pass (you can keep working)
Start:

    caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass day --workers 2 --nice 10

- It uses 2 processor cores at low priority, so the laptop stays usable. If it feels slow, stop it (see "Pause")
  and start it again later with `--workers 1`.
- The results do not depend on how busy the laptop is (the day pass only collects counts, not times).
- It takes about 6 hours of running in total. It does not have to be done in one go.

## Night pass (leave the laptop alone)
Start before you go to bed, and do not use the laptop until it ends:

    caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass night --max-hours 6.5

- It stops by itself after about 6.5 hours (it finishes the current task first, which can take up to about
  half an hour more).
- The night pass needs two nights (about 6.5 hours, then about 2.5 hours). On the second night, run the same
  command again: it continues where it stopped, and first finishes anything the last stop left half done.
- It measures times, so the Mac must be quiet: close other apps and do not start downloads or updates.
  After each run the runner checks how much processor time other programs used; if they used more than one
  core, the run is done again automatically (a little, within a fixed limit). The rest of the night is not
  affected.

## Check progress
At any time (also while a pass is running, in a second Terminal window):

    /usr/bin/python3 scripts/phase5_run.py --pass status

It prints how many runs are done for each part (D1 to D5 are the day parts, N1 and N2 the night parts).
The full log is in `results/phase5_run.log`.

## Pause and resume
- Gentle pause (recommended): `touch results/phase5_STOP`. The runs that are already going finish, then the pass stops.
- Quick stop: press Ctrl-C in the Terminal window, or `kill <number>` with the runner's process number. The runs
  that were going are stopped too, are not saved, and are simply done again later.
- Resume: `rm results/phase5_STOP` (if you made one), then start the same command again. Finished runs are
  never repeated.

## When is it done?
When `--pass status` shows every part at its planned number (N1 counts the first two repeats; the extra third
repeats are not counted), tell Claude. The analysis (Phase 5 report) comes after that.

## If something goes wrong
- "results/phase5_STOP exists": delete it with `rm results/phase5_STOP` and start again.
- The Mac went to sleep: just start the same command again; nothing is lost except the runs that were going.
- Anything else: copy the last lines of `results/phase5_run.log` and ask Claude.
