# Tracking shift findings

Setup: Steam Frame with 4 base stations. QuestLHSync 1.28.

Times are counted from the start of the resting test (T+0:00), in minutes and seconds. Negative times are before it.

## Summary

There are at least two different problems. A third shift is not explained.

| Shift | Cause | Status |
|---|---|---|
| Resting, about T+3:00 to T+8:00 | QuestLHSync changed its alignment while it saw almost only one base station | Likely cause found. Fix written, replayed and installed |
| Leaving and coming back | The headset's map of the room seems to move | Not fixed |
| Around T-27:00 | Unknown | Not fixed |

## 1. Resting shift (about T+3:00 to T+8:00)

- From T+3:58 to T+7:50, almost every useful sighting came from one base station.
- Live, the trackers moved 7-8 cm from where they were at T+0:00. Most of that was downward (5.5 cm).
- At T+8:00 more sightings from other stations arrived. The trackers went back to within about 1 cm.
- The user looked toward all four stations and said that fixed it. QuestLHSync logged a new alignment at T+9:18.
- One station is not enough to fix the alignment in place. The log shows the fit was sometimes trusted with only
  2-4 sightings from other stations.

## 2. Leaving and coming back

- Since v1.28 was installed, the log has 75 headset position breaks of 30 seconds or more.
- In 37 of them, QuestLHSync found a new alignment within a minute.
- All 37 differed from the last logged alignment by at least 25 cm. The middle value was 89 cm and 8 degrees.
- The middle time to find it was 12 seconds. The longest was 47 seconds.
- The other breaks were not looked into.

## 3. Shift around T-27:00

The user said everything shifted, gradually, by 10 cm or more, shortly before getting up.

- The alignment sent to the trackers did not jump more than 0.7 cm from about T-35:00 to T-27:00.
- The base stations moved less than about 1 cm in QuestLHSync's samples.
- The headset made no jump over 3 cm between position updates. Slow drift would not show up in that check.
- Two stations were in clear view. A tilt could not be measured reliably.
- No new level readings were taken from T-53:28 to T-26:20.
- The first reading after that was 0.09 degrees, which points against a large lasting tilt.
- Possible causes: slow headset drift, or a tilt the cameras could not see. Neither is proven.
- The fix below does not explain or fix this shift.

## The fix

Files: `src/driver/sync.cpp` (`Solver::Step`) and `src/driver/sync.h` (`HOLD_N = 10`, `HOLD_CELLS = 3`).
Installed on the PC at T+72:00.

The alignment now holds still until at least two base stations have each been seen, in the last minute, at least
10 times and from at least 3 different spots. Finding a whole new alignment still works as before. The hold does not
apply for the first minute after a tracking jump or break, or when only one base station is set up.

**Downsides:**

- If the headset drifts while only one station is visible, QuestLHSync will not follow it until it sees a second
  station or finds a new alignment.
- A very still head may be held even with two stations in view.

### Versions tried

| Version | Rule for letting go | Biggest move, T+0:00 to T+8:00 |
|---|---|---|
| Old code | No hold | 7.5 cm |
| First | 10 sightings in 5 minutes | 2.0 cm |
| Second | 3 spots in 1 minute | 5.0 cm (3 stray sightings released it) |
| Current | 10 sightings and 3 spots in 1 minute | 2.0 cm |

### Test on the resting recording

Distance a tracker moved from its place at T+0:00:

| Time | Old code | Current fix |
|---|---|---|
| T+4:00 | 5.1 cm | 0.0 cm |
| T+6:30 | 4.9 cm | 0.0 cm |
| T+7:50 | 7.3 cm | 0.0 cm |
| Largest, T+0:00 to T+8:00 | 7.5 cm | 2.0 cm |
| T+9:30, after getting up | 6.5 cm | 6.5 cm |

0.0 cm is expected, because the alignment is frozen. It does not prove that the frozen place was exactly right.

### Test on older recordings

| Recording | New alignments, old code | New alignments, fix | Largest difference | Time over 2 cm apart |
|---|---|---|---|---|
| Older recording 1 | 2 | 2 | 0.6 cm | 0 s of 8517 |
| Older recording 2 | 14 | 15 | 5.5 cm | 11 s of 13369 |

In recording 2, the difference is at 1701-1710 s and 1744 s, while both versions recover from the same tracking break.
The fix reached the final place about 10 seconds sooner there, and both then agreed again. That is one case, so it
does not show the fix is better in general. The extra new alignment is in the same recovery.

## Lower cameras (Steam Frame, experimental)

- Setting `lowerCameras`, off by default.
- The headset sends the two lower cameras' lights while the head tilts back far enough that one of them looks up.
- While leaning back, one of them looks up about 97% of the time (1% upright).
- The two missing stations were in their field of view about 100% of that time.
- PC driver and headset package installed from T+72:00 to T+75:00, with `lowerCameras` on.
- First live test, lying down (about 3 minutes): the lower cameras switched on when the head tilted back and sent
  frames at the same rate as the upper ones.
- They see far more light than the upper cameras (about 32,800 spots against 15,700), but almost all of it is not
  from a base station. Checked with `qlhs_replay --lower --rays` and the live alignment:

  | Camera | Spots | Within 0.5 deg of a station | Mostly |
  |---|---|---|---|
  | 0, lower | 16,578 | 99 | station B |
  | 1, lower | 16,183 | 21 | |
  | 2, upper | 8,950 | 0 | |
  | 3, upper | 6,786 | 2,164 | station A |

- So camera 0 does seem to see one more station a little (about one sighting every 2 seconds), more often than chance.
  The rest is lamps or reflections.
- The replay itself never locked on, so these numbers use the live alignment and the station positions in the current
  reference frame. The reference frame changed between T+23:00 and T+81:00, so older saved states do not match.

## Code review

The first review found 8 problems, 5 of them important, all fixed. The review of the current hold found 3: a
single-station setup would be held forever (fixed), an overlong comment line (fixed), and the very still head (left).

## Still to do

- [x] The resting recording and two older recordings, old code against the current fix
- [ ] Test the downsides: headset drift with one station visible, and a very still head
- [x] Install it on the PC and the headset
- [x] Headset S1.29 (T+97:00): skips camera images older than 0.25 s. Before it, switching the lower cameras on again
  sent a few minutes-old images, which made the reader's average delay look like 15.5 ms. Otherwise the lower
  cameras add about 0.2 ms of delay and about 1.4% of one headset core. Short test: no issues
- [ ] Longer live test of the fix and the lower cameras. Check that no old images are sent now
- [ ] Rebuild the PC driver so it also says S1.29
- [ ] Work on the T-27:00 shift and on leaving and coming back

## How this was measured

- The replay used the headset's own camera calibration, a starting timing of 5.5 ms, and the recorded clock data.
- The replay of the old code gave 7.5 cm, close to the 7-8 cm seen live.
- Replay results start from the saved settings of the resting session, not the ones saved before each recording.
- Distances are compared with T+0:00. They say nothing about an error that was already there.

## Corrections made along the way

- Early guess: lying down causes the sudden "level" corrections. Only five large ones were checked, so this is unproven.
- Suspected and set aside for the T-27:00 shift: the level correction at T-60:00 and a 24 cm tracker jump at T-27:26.
  The shift was gradual, so neither fits well.
