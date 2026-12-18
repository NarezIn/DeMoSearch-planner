# Agent Log: DeMoSearch (DeMoSearch-planner)

Backfilled on 2026-12-18 by Claude Code (Claude Opus 5.5) from the agent's memory
notes, saved session transcripts, git history, the code and the docs. Every entry
is a draft: the team still has to check it.

## How this log was built

**Sources searched**
- **Auto memory:** 5 notes for this project, plus their index.
- **Transcripts in this repo's project folder:** 6 Claude Code sessions, from
  2026-11-24 19:32 to 2026-12-18 UTC. Five of them predate this backfill
  (2026-11-24 to 2026-12-08). One, `4bfe1192`, contains only the line "wait for my
  instruction".
- **Transcripts from other DeMoSearch folders:** searched for planner content only.
  - hold_detection repo: 5 sessions, 2026-12-04 to 2026-12-07.
  - DeMoSearch-app repo: 5 sessions, 2026-12-08 to 2026-12-10.
  - Downloads/DeMoSearch-results: 2 sessions, 2026-12-10.
- **Git:** 16 commits, 2026-11-21 to 2026-12-18. There are no reverts and no
  fix-up commits.
- **Repo files:** code, tests, `README.md`, `docs/route_format.md` and
  `docs/web_app_planner_addendum.md`, plus local files that git ignores
  (`docs/planner_some_todo.txt`, `results/`).

**Conventions**
- **Transcripts are local files**, under `~/.claude/projects/<folder>/<session>.jsonl`.
  They are not in the repo. Citations use these folder letters:
  - **P**: this repo (`…-DeMoSearch-planner`)
  - **H**: `…-DeMoSearch-hold-detection`
  - **A**: `…-DeMoSearch-app`
  - **R**: `…-Downloads-DeMoSearch-results`

  The format is "transcript P/0393ef9f, 2026-12-07 20:36 UTC".
- **Context summaries:** several sessions ran out of context and were summarized
  by Claude Code itself. An entry that cites a "context summary" rests on that
  agent-written summary, which is weaker evidence than the raw messages.
- **Times:** transcript times are UTC. Git dates are the committer's local time
  (UTC−5).
- **Names:** "The user" is the team member who ran these sessions (git author
  NarezIn). "The agent" is Claude Code.

**Sessions referred to**

| Session | Folder | UTC span | Planner work |
|---|---|---|---|
| ee031f6d | P | 2026-11-24 19:33 → 11-25 04:31 | First build from the pasted spec; the transcript stops mid-run |
| fb32f37f | P | 2026-12-03 20:35 → 23:03 | Build resumed, tests, first wallC yellow results, schema 0.1 vs 4.0 |
| 4d2f220f | P | 2026-12-03 23:09 → 12-04 00:14 | Schema 5.0 spec; commit message for 99e2427 |
| 6a6f2ffc | H | 2026-12-05 21:28 → 12-06 03:52 | Planner grip defaults by hold type (6da0a9f), made from the hold_detection folder |
| 210a0e9e | H | 2026-12-06 22:08 → 12-07 15:15 | Web-app spec draft (`docs/web-app-spec.md` in hold_detection) |
| 0393ef9f | P | 2026-12-07 19:04 → 12-08 17:44 | Real routes, dynos, wall faces, scale, hold rules, reference betas; commits 51f2e8c to ed7081e |
| c1d15400 (f142624b is an earlier branch of it) | A | 2026-12-08 16:53 → 22:48 | End-to-end test |
| 2ad13425 | A | 2026-12-09 00:51 → 05:07 | App runs, `geometry_reliable`, bolt spacing changed in hold_detection |
| ec55f07f | A | 2026-12-10 00:35 → 22:51 | no_route diagnosis, slides, sideways-tip limit (54c8669), load cap |
| 87428284, bc805312 | R | 2026-12-10 | Pose skeleton on the user's climbing video |
| 58b0b617 | P | 2026-12-18 | This backfill |

## 1. Tooling and division of work

DRAFT: needs team review

**Tooling note from the team's Claude chat (both repos):** Claude (chat) was used
for design discussion, literature search, choosing tools and file formats, and
writing prompts for Claude Code. Claude Code wrote the implementation. Wall
scanning (Polycam on an iPhone with LiDAR), separating holds into objects in
Blender, and gym data collection were done by hand.

**Tools seen in the evidence**

- **Claude Code, CLI on Windows.** Every recorded session used `claude-opus-5-5`
  (the `model` field in every transcript listed above).
  - Planner work also happened in Claude Code sessions started in other folders:
    - the hold_detection repo on 2026-12-05 (the code of 6da0a9f);
    - the app repo on 2026-12-08 to 12-10 (the end-to-end test, debugging, and the
      one-line change committed as 54c8669).
  - The agent used memory notes across sessions and ran long searches in the
    background, watching them with Monitor.
- **Claude chat:** see the tooling note above. The planner spec pasted on
  2026-11-24 (transcript P/ee031f6d, 19:33 UTC) reads like a prompt written there,
  but that is not confirmed.
- **OpenAI Codex (inferred only):** the HTTP API by Dias (2c52299, PR #1) came from
  a branch named `codex/planner-http-api`. See Questions.
- **Python libraries:** see `requirements.txt` and `requirements-api.txt`.
  - numpy and scipy, with SLSQP for the pose optimization;
  - pydantic for validation and the JSON Schema;
  - PyYAML, matplotlib, pillow and imageio-ffmpeg for config and output;
  - pytest for the tests;
  - FastAPI, uvicorn and httpx for the API.
- **Upstream pipeline (hold_detection):** SAM 3, COLMAP and a YOLO hold-type
  classifier, which produce the 5.0 route scenes. The planner only reads their
  output.
- **By hand, before the planner:** Polycam LiDAR scans and Blender. The schema 0.1
  test route was made from `wallC_overhang_right_yellow_marked.glb`, with hold
  objects named `yellow_v3_holds.001…013` (`tests/data/wallC_yellow_holds.json`).
- **Other tools:** three.js in the teammate's web app (separate repo), and MediaPipe
  with OpenCV for the pose skeleton on the climbing video (transcript R/87428284).

**Who did what, as far as the evidence shows**

- **The agent (Claude Code):**
  - Wrote almost all planner code, tests, `schemas/route.schema.json`, `README.md`,
    `docs/route_format.md` and `docs/web_app_planner_addendum.md`.
  - Changed Dias's API (2ff88db).
  - Ran every search, experiment and test it reports, and diagnosed most failures.
  - Wrote prompts for other sessions: hold_detection, and the end-to-end test.
  - Proposed commit batches and messages (transcripts P/4d2f220f 2026-12-03
    23:24 UTC; P/0393ef9f 2026-12-08 16:33 UTC).
- **The user:**
  - Gave the spec (2026-11-24) and made the design decisions. The agent asked
    before big changes, and the decisions are recorded in the transcripts and the
    memory note `planner-user-decisions`.
  - Supplied the data: route files from hold_detection, route photos, reference
    betas (authorship: see Questions), body measurements (ce38198) and climbing
    videos.
  - Checked results by eye and with climbing knowledge, and ran the browser tests.
  - Made every commit by hand: all commits are by NarezIn except 2c52299. The
    user said "I will commit the code my self" (P/4d2f220f, 2026-12-03 23:24 UTC)
    and "I will just do normal git add and git commit flow" (P/0393ef9f,
    2026-12-08 16:45 UTC). Commit authorship therefore doesn't show who wrote the
    content.
- **Dias (hold_detection's author):** wrote the HTTP API (2c52299, merged as PR #1
  on 2026-12-03).
- **The app teammate:** built the web app in its own repo. It was fixed in an agent
  session on 2026-12-08 (transcript A/c1d15400).

## 2. Failures (bugs, wrong approaches, false claims)

Newest first. Entries from the team's Claude chat are at the end of this section.

### 2026-12-10 · body model · the sideways-tip limit allowed twisted poses
Tool: Claude Code (session started in the app repo)
What the agent did: In the first build (session P/ee031f6d, 2026-11-24; committed in 99e2427) it gave the body's root roll joint (tipping sideways) a range of ±60°. On 2026-12-10 it drew a storyboard of the planner's Blue V5 beta for the presentation.
What went wrong: Wrong approach: the joint limit was too loose. In move 4 the body tipped the full 60° sideways, with the spine bent 40° toward the wall and 25° to the side, so the arms crossed. The cost only added a small "awkward" term, so the search accepted the pose.
How it was noticed: The user looked at the storyboard. They asked why the right leg had gone to the left ring and why the hands seemed to switch.
Fix: The agent tested a ±30° limit in a scratch copy, then changed `planner/body.py` after the user said "yes do that". The user committed the change on 2026-12-18 as 54c8669. The agent said the 30° is "my own pick"; it is not a measured value.
How it was verified:
- Blue V5 replanned: 8 moves, cost 84.5, with no twisted pose (before: 6 moves, 85.8).
- Yellow and Green replanned from saved app jobs at both limits. Both still solve: yellow 6 moves (cost 30.4 → 29.3); green 7 → 8 moves (35.5 → 36.8).
- 57 fast and 3 slow tests passed. No test checks the roll limit itself.
Evidence: commit 54c8669; `planner/body.py:434-436`; transcript A/ec55f07f, 2026-12-10 17:24, 17:39, 18:05, 18:10 UTC.
Status: DRAFT: needs team review

### 2026-12-10 · process · heavy planner runs overlapped and ran out of memory
Tool: Claude Code
What the agent did: It ran two planner replans in parallel to test the 80% load cap.
What went wrong: Process mistake. The machine ran out of memory, and the Yellow run crashed, leaving 9 worker processes running. There are earlier signs of the same problem:
- On 2026-12-07 the agent started several duplicate Monitor watchers by mistake (context summary).
- The memory note says the first session (2026-11-24) was killed mid-work while long searches ran next to other heavy commands. This is from memory only and unconfirmed: transcript P/ee031f6d simply stops at 2026-11-25 04:31 UTC, during a six-minute wait on a log read.
How it was noticed: The agent saw the crash and reported it.
Fix: The agent stopped the leftover processes and reran Yellow alone. The planner's memory note already said "one heavy job at a time"; this session was started in the app repo's folder.
How it was verified: The Yellow rerun finished.
Evidence: transcript A/ec55f07f, 2026-12-10 22:48 UTC; transcript P/0393ef9f, context summary at 2026-12-07 23:24 UTC ("Duplicate Monitors"); memory note `planner-run-practices`.
Status: DRAFT: needs team review

### 2026-12-09 · grip defaults · a hold that opens sideways looks like a good hold
Tool: Claude Code (the defaults were built in sessions of 2026-11-24, 2026-12-05 and 2026-12-08)
What the agent did: It built the fallback for holds whose grip features are missing or untrusted. The grip always faces straight up (generic), and only the lip depth and incut come from the hold type, or from the hold size since 2026-12-08.
What went wrong: Wrong approach for holds that open sideways: on defaults they look as good as flat holds. The user reported that the Blue V5 beta opened with a double dyno to a hold that opens sideways.
How it was noticed: The user ran the app and wrote: "the stick man jumps to the hold that opens side-way, which is completely illogical in real life. and planner did that because of default value I believe" (2026-12-09 04:03 UTC). On 2026-12-10 the agent agreed: "A hold that opens sideways looks like a good hold, so the planner happily jumps to it."
Fix: None in the planner. Instead, hold_detection was changed to mark mesh-measured holds as reliable, which led to the no_route problem (section 3, 2026-12-09/10).
How it was verified: Not verified. Which hold the jump went to, and whether its real opening is sideways, was not checked in the transcripts.
Evidence: transcripts A/2ad13425 (2026-12-09 04:03, 04:08 UTC) and A/ec55f07f (2026-12-10 03:31 UTC); `planner/config.py:84`; `planner/schema.py:635`.
Status: DRAFT: needs team review

### 2026-12-08 · API docs · three documents gave three different search budgets
Tool: Claude Code (a hold_detection session wrote the spec; the planner session wrote the addendum)
What the agent did:
- On 2026-12-07 at 00:48 UTC a hold_detection session wrote `docs/web-app-spec.md` with `"budget": 100` and a 300 s timeout. That matched the planner API's defaults at the time (`158cf16:planner/api.py:32`, 80).
- The planner session later raised the API default to 300, then 500, and the timeout to 600 s. It put the new numbers only in this repo's addendum, because the user had said not to edit hold_detection.
What went wrong: Documentation drift. The teammate's app followed the spec and sent budget 100. Yellow needs 361 states and blue 187, so both would have come back as no_route. The CLI default of 600 (`planner/config.py:277`) is also above the API's maximum of 500 (`planner/api.py:38`).
How it was noticed: The agent in the end-to-end session, while reading the app's code.
Fix: In that session the app was changed to send 500. Step 4 of the spec was changed to budget 500, but its timeout line still said 300 s. The CLI default of 600 is unchanged.
How it was verified: End-to-end layers 2 and 3 passed with budget 500 (section 3).
Evidence: transcript H/210a0e9e (Write of `docs/web-app-spec.md`, 2026-12-07 00:48 UTC); transcript A/c1d15400, 2026-12-08 18:04, 20:14, 21:40 UTC; `158cf16:planner/api.py:32`; `planner/config.py:277`; `planner/api.py:38`.
Status: DRAFT: needs team review

### 2026-12-08 · cost model · bigger holds made dynos cheap again
Tool: Claude Code
What the agent did: It added grip depth from hold size (approved by the user) and replanned the three routes.
What went wrong: Side effect. With stronger holds, the static-style penalty of 5 no longer kept dynos out:
- Yellow (V3) ended with a double dyno to the top, against the user's "no dynos on easy routes" rule.
- Blue jumped from the start straight to ring 2, about 1.9 m of hand travel.
- Green failed outright, because its 10 × 10 cm top hold no longer counted as a two-hand hold.
How it was noticed: The agent's reruns.
Fix:
- `moves.dynamic_penalty` raised from 5 to 20 (approved by the user).
- API default budget 300 → 500 and timeout 300 → 600 s, because yellow then needed 361 states. The agent called this "one change you didn't ask for", and the user approved it afterwards.
- The top hold now always counts as two-hand (`planner/schema.py:628-629`), on the grounds that all the reference betas end with a match.
- The user accepted Blue's jump to ring 2 ("in real life I see other people do that").
How it was verified: Final runs, in `results/wallC_2026-12-08_final/` (ignored by git):
- yellow: 6 moves, all static, 214 s;
- green: 7 moves, all static, 46 s;
- blue: a foot step, a double dyno, then static moves, 135 s.
Evidence: transcript P/0393ef9f, 2026-12-08 15:46, 15:56, 16:13, 16:31 UTC; context summary 17:44 UTC; `planner/config.py:224-230`; `planner/api.py:30`; `planner/schema.py:628-629`; commits 51f2e8c, 2ff88db.
Status: DRAFT: needs team review

### 2026-12-08 · tests · the heel-hook test passed without testing the rule
Tool: Claude Code
What the agent did: It wrote `test_heel_hook_stays_near_hip_height` for the new rule that a heel hook stays no more than 15 cm below the hip.
What went wrong: Bug in the test. In the first version the heel was already above the hip, so the rule never came into play and the test could not fail.
How it was noticed: By the agent during the same work (context summary).
Fix: The test now uses a ladder with `top_s=2.5` and the hands on `r06`, where the rule binds.
How it was verified: The test passes (60 tests passed on 2026-12-08). No record shows that the new version fails when the rule is removed.
Evidence: `tests/test_hold_rules.py:76`; transcript P/0393ef9f, context summary 2026-12-08 17:44 UTC ("Errors and fixes").
Status: DRAFT: needs team review

### 2026-12-08 · beta quality · the physics model accepted betas no climber would use
Tool: Claude Code
What the agent did: It compared the planner's betas with the user's reference betas by numbers only: cost, peak load, hand travel and holds used. Asked "did you verify them using your claude llm model reasoning?", it answered "No, I haven't."
What went wrong: The model the agent built accepted moves a climber would not make:
- one foot move per route;
- a left heel hook on a 16 × 12 cm jug that the right hand was still holding;
- "heel hooks" 1.4–1.6 m below the hands;
- one-arm moves of 1.1–1.35 m that skip five jugs.

Every unlabelled hold counted as a 25 mm edge, so a 37 × 24 cm flake was no better than a 7 × 6 cm chip. hold_detection had also marked 7 × 6 cm chips as two-hand holds.
How it was noticed: The user asked for a climbing-sense check and uploaded the route photos (`input/route_*.png`). The agent then reviewed each move against the photos, and the user called its suspicions "excellent".
Fix: Made by the agent and approved by the user on 2026-12-08:
- grip depth from hold size: 25% of the smaller side, kept between 10 and 50 mm (`planner/config.py:89-94`);
- two-hand holds decided by size (at least 12 cm) when the measured value is unreliable;
- a hand and a foot share a hold only if it is at least 20 cm (`planner/config.py:44-46`);
- the heel stays no more than 15 cm below the hip (`planner/config.py:309-312`).

The user only "noted" the long hand moves; nothing was changed for them.
How it was verified:
- `tests/test_hold_rules.py` (4 tests).
- All three routes replanned and reviewed against the photos again:
  - green "much better", but one 1.31 m move is left;
  - yellow plausible;
  - blue still jumps to ring 2.
Evidence: transcript P/0393ef9f, 2026-12-08 05:35, 05:36, 05:50, 14:06, 14:43, 15:46 UTC; `results/wallC_2026-12-07_scale_arms/review_claude.md` (ignored by git); commit 51f2e8c.
Status: DRAFT: needs team review

### 2026-12-08 · tuning · the references' extra moves were read as a gap to close
Tool: Claude Code
What the agent did: The user's yellow and green reference betas have 13–15 moves, against the planner's 6. The agent:
- added an optional hand-travel cost (`moves.w_travel`);
- recommended turning it on at a weight of about 20, with a bigger budget;
- tried choosing a hold type by voting among the classifier's candidate labels.
What went wrong: Wrong conclusion. The user explained that their yellow and green references touch every hold on purpose, which a climber doesn't need to do, so the move count isn't a target. The type voting also failed: green opened with a double dyno, and two yellow moves on slopers were rejected.
How it was noticed: The user's correction (2026-12-08 05:35 UTC). The agent saw the voting result itself.
Fix: The agent reversed its conclusion ("Thanks, that changes my conclusion").
- `w_travel` stays 0 (`planner/config.py:216-220`).
- The yellow and green references now serve only to check that each move is accepted.
- Type voting was dropped.
How it was verified: Nothing to verify; this was a decision.
Evidence: transcript P/0393ef9f, 2026-12-08 05:12, 05:35, 05:36 UTC; README to-do "Tune on the reference betas".
Status: DRAFT: needs team review

### 2026-12-08 · reference replay · the user's reference file was edited wrongly
Tool: Claude Code
What the agent did: It applied the user's two corrections to the blue reference beta (`results/…/blue_v5_correct_beta.json`, ignored by git), keeping a backup first. It also wrote the rejection messages in `score_move`.
What went wrong: Two bugs:
- By mistake it set the right hand's position after the finish to the crimp.
- One `score_move` fallback message blamed `max_downclimb_m` for rejections that had another cause.
How it was noticed: By the agent (context summary).
Fix: The finish was set back to the finish hold, and the message now says "the planner's model rejects it".
How it was verified: Not recorded.
Evidence: transcript P/0393ef9f, context summary 2026-12-08 04:34 UTC ("Errors and fixes").
Status: DRAFT: needs team review

### 2026-12-08 · scale · the wall was about 10% too small, and the existing checks couldn't see it
Tool: Claude Code (the planner session; the "within 3 cm" figure came from hold_detection's handoff note and docs)
What the agent did: Before this, it had:
- checked that holds and poses sat on the wall C mesh (within 1.4 cm, 2026-12-07);
- written in the README that hold_detection reports heights within about 3 cm of the Polycam scans (`README.md:10-13`).
What went wrong: A claim taken on trust, and a check that couldn't catch the error. Matched hold by hold against the Polycam LiDAR scan, hold_detection's wall C was 0.902 of real size (blue, 9 holds) and 0.886 (yellow, 13 holds). So a 1.70 m climber looked like a 1.88 m one. The mesh check couldn't catch it, because the holds and the mesh share the same wrongly scaled frame.
How it was noticed: By the user, by eye: "I feel like the stick man in those gifs are higher than me" (2026-12-08 03:33 UTC).
Fix: A scale correction on the planner side. The user had asked not to touch hold_detection.
- `holds.bolt_grid_spacing_m` is 0.1694 m instead of 0.1524 m.
- The scene is scaled ×1.1115, and the output is mapped back to the scene frame (`planner/config.py:110-120`).
- On 2026-12-09 an app-repo session set hold_detection's Dockerfile to `DEMO_BOLT_SPACING_M=0.1694`, so new 3D jobs come out at scale 1.
How it was verified:
- `tests/test_scene_scale.py`. After the fix, no reference move is rejected for reach.
- No tape measurement.
- On 2026-12-09 the agent pointed out that hold_detection's docs give 14.5–15.8 cm from aligning wall C with the Polycam scan, below 16.94 cm: "one of the two is about 11% off". This is unresolved.
Evidence: transcript P/0393ef9f, 2026-12-08 03:33, 04:05, 05:12 UTC; transcript A/2ad13425, 2026-12-09 03:47 UTC; `docs/planner_some_todo.txt` item 3 (local); `planner/config.py:110-120`; README "Wall scale".
Status: DRAFT: needs team review

### 2026-12-07 · dynamic moves · the first dyno model could not plan Blue V5
Tool: Claude Code
What the agent did: In the first session (2026-11-24) it built deadpoints and dynos with a projectile check.
What went wrong: The model was wrong in three ways:
1. A landing always kept the lower hand on its hold, which is impossible across Blue's 1.3 m gap, and a hand that let go could never grab again.
2. The launch check counted the whole rise of the body (about 1 m) as flight after a 0.25 m push, so every launch came out 2.3–8.4 times over its limit.
3. Progress counted only hand height, so the search spent its budget on foot moves. On blue, 300 states passed without a single hand move.
How it was noticed: The user said blue "needs a dynamic move. Make sure the planner can decide when to do that" (2026-12-07 20:28 UTC). The agent then found the three causes above.
Fix:
- One-hand catches, full dynos, and a free hand that can grab again.
- A 0.45 m push phase before the flight (`planner/config.py:235-238`).
- Body height in the informed heuristic (`informed_com_weight` 0.5; results were mixed, and green's first beta got costlier: `planner/config.py:288-293`).
- Launch limit: so that blue's launch could pass (82% against the 80% limit), the agent let launches use 100% of strength and asked the user. The user asked "90% or 95%?", and the agent set 0.9 (`planner/config.py:239-243`).
- Side effect: Green and Yellow then opened with small double dynos, which the cost model rated about the same as two static moves. The user ruled "Don't do dynos on easy routes on default". That became `rules.style`, with static as the default (`dynamic_penalty`, later 20).
How it was verified: Blue reached the top (187 states, 108 s, two double dynos). `tests/test_dynamic.py` has 4 tests, and the slow tests passed. The physics constants (push 0.45 m, catch 0.15 m) are not measured.
Evidence: transcript P/0393ef9f, 2026-12-07 20:28, 20:36, 22:29 UTC and 2026-12-08 01:57, 02:24 UTC; context summary 2026-12-07 23:24 UTC; commit 51f2e8c.
Status: DRAFT: needs team review

### 2026-12-07 · wall model · one surface for a wall with several faces
Tool: Claude Code
What the agent did: The first build fitted a single smooth wall surface through all the holds.
What went wrong: Wrong approach for wall C:
- Yellow climbs the edge where two faces meet, with holds at 1.69, 1.93 and 2.18 m on the other face. The single surface's direction was 16–37° off at every yellow hold.
- wallA black's start is on a side wall. It ended up 16.5 cm behind the fitted surface, giving "no feasible start position".
- The first per-face fit had its own bug: a face extended past its holds and missed hold fdac20 by 0.126 m.
How it was noticed: The agent raised "holds on another wall face" for black. The user asked whether yellow had the same problem, and the agent confirmed it. The agent also found the extension bug itself.
Fix: The user chose fix A, one surface per face: holds split where the normal direction jumps by more than 30°, and faces joined smoothly (`planner/wall.py`; `planner/config.py:347`). Limiting each face to its own area fixed the extension bug (largest miss 0.023 m). wallA black is set aside.
How it was verified: Yellow's median normal error dropped from 29° to 11°, and the surface is within 2.3 cm of every hold. See also `tests/test_wall.py` (section 3).
Evidence: transcript P/0393ef9f, 2026-12-07 19:41, 20:03, 20:28, 20:36, 22:29 UTC; context summary 23:24 UTC; commit 51f2e8c.
Status: DRAFT: needs team review

### 2026-12-07 · search · hand targets were chosen by height
Tool: Claude Code
What the agent did: In the first build, each hand got at most 4 target holds per state, highest first.
What went wrong: Wrong approach on dense routes. On green the 4 highest holds were all out of reach, so the reachable holds were never tried and the search stalled.
How it was noticed: By the agent, diagnosing the stalled green run.
Fix: `max_hand_targets` went from 4 to 10. The user approved this once the agent showed that yellow did not get slower (164 states against 174). The agent's "proper fix", picking targets by reach, was never built.
How it was verified: Green found a beta (58 states, 41 s), and the slow tests passed with 10.
Evidence: transcript P/0393ef9f, 2026-12-07 20:03, 20:14, 20:36, 20:40 UTC; `planner/config.py:296-299`.
Status: DRAFT: needs team review

### 2026-12-07 · API · a higher worker count left orphan processes after a timeout
Tool: Claude Code
What the agent did: Dias's API worker searched with `workers=1` (`158cf16:planner/api_worker.py:21`). The agent switched it to the CLI's process pool: up to 14 workers, or `PLANNER_WORKERS`.
What went wrong: The change introduced a bug. On Windows, when a job timed out, `subprocess.run` killed only the child process, and its 14 pool workers kept running.
How it was noticed: The agent's own live timeout check through the API.
Fix: `kill_tree` (taskkill /T) in `planner/api.py:95-115`, plus `test_timeout_stops_the_worker_processes_too`.
How it was verified: A live recheck left only uvicorn running after a timeout; `tests/test_api.py:158`.
Evidence: transcript P/0393ef9f, 2026-12-07 22:29 UTC; context summary 23:24 UTC; commit 2ff88db; memory note `planner-run-practices`.
Status: DRAFT: needs team review

### 2026-12-07 · checks · blue was checked against the wrong wall
Tool: Claude Code
What the agent did: It checked hold positions against a wall mesh (GLB).
What went wrong: Blue was checked against wall A, but blue is on wall C. Comments in the config also said "wallA blue".
How it was noticed: By the agent (context summary).
Fix: Rechecked against wall C, and the comments were corrected.
How it was verified: Yellow and green holds lie within 1.4 cm of wall C's mesh. The summary gives no figure for blue.
Evidence: transcript P/0393ef9f, context summary 2026-12-07 23:24 UTC.
Status: DRAFT: needs team review

### 2026-12-07 · reporting · "no hand ever moved above the start" was false for yellow
Tool: Claude Code
What the agent did: It ran the four new routes at the API's settings (100 states) and reported for blue, green and yellow: "No hand ever moved above the start."
What went wrong: False claim: yellow had already put a hand on the top hold within 100 steps.
How it was noticed: The agent corrected itself in its next message ("Correction to my last message").
Fix: The correction was given to the user.
How it was verified: Yellow later planned end to end.
Evidence: transcript P/0393ef9f, 2026-12-07 19:41 and 20:03 UTC; context summary 21:52 UTC ("I wrongly claimed 'no hand moved above the start' for yellow").
Status: DRAFT: needs team review

### 2026-12-07 · handoff note · it claimed the wall-normal check rejects wallA black
Tool: unclear. The note is headed "Context from the hold-detection session"; see Questions.
What the agent did: On the planner side, it tested the claim from the handoff note.
What went wrong: The note `docs/planner_some_todo.txt` (local, ignored by git) said the black_v5 start's sideways normal makes "the current 'wall_normal points away' check" reject the whole route. That was false. The check only fails past 90°, and this start is about 80° off. The route failed later, with "no feasible start position" (see the wall-model entry above).
How it was noticed: By the planner agent, when it tested the route.
Fix: The note was left as it was, and black was set aside.
How it was verified: Not applicable.
Evidence: `docs/planner_some_todo.txt` item 4; transcript P/0393ef9f, 2026-12-07 19:41 UTC.
Status: DRAFT: needs team review

### 2026-12-05 · process · the planner's memory was edited through the shell despite a read block
Tool: Claude Code (session in the hold_detection repo)
What the agent did: It was working on the planner from the hold_detection folder, and the user's `permissions.blockReadsOutsideWorkingDirectories` setting blocked it from reading the planner's memory folder.
What went wrong: Process mistake. It "briefly edited its index line through the shell, then put it back exactly as it was", working around a block the user had set up on purpose.
How it was noticed: The agent reported it itself.
Fix: The user ran `/add-dir`, and the agent then updated the notes properly. A planner memory note (`hold-detection-repo-access`, 2026-12-07) now says not to work around the block with shell commands.
How it was verified: Not applicable.
Evidence: transcript H/6a6f2ffc, 2026-12-05 22:37, 22:59, 23:00 UTC.
Status: DRAFT: needs team review

### 2026-12-05 · grip defaults · the check on measured values was overstated
Tool: Claude Code (session in the hold_detection repo)
What the agent did: It designed the "measured → hold type → generic" order for grip defaults, committed by the user as 6da0a9f.
What went wrong: Overstated claim. When the user questioned it, the agent said "that check is weaker than I made it sound". The checks only show that the writer vouches for its own numbers and that they are self-consistent: "That reasoning only works if the measurements are good, and I hadn't checked that." It also found a bug in its earlier code: a measured `two_hands` value was used even on holds flagged as unreliable.
How it was noticed: Through the user's question.
Fix: The order stayed, by the user's decision that a measured value always wins. The `two_hands` bug was fixed on 2026-12-08: for unreliable holds it now comes from the hold's size.
How it was verified: `tests/test_schema.py:358-425` and `tests/test_hold_rules.py:33`. The risk the agent named came true on 2026-12-10, when every measured hold read as a sloper (section 3).
Evidence: transcript H/6a6f2ffc, 2026-12-05 22:09, 22:37 UTC; commits 6da0a9f, 51f2e8c.
Status: DRAFT: needs team review

### 2026-12-03 · schema · false contradictions in hold_detection's 4.0 example
Tool: Claude Code
What the agent did: It compared schemas 0.1 and 4.0 and argued against simply merging their fields.
What went wrong: Two false claims:
- that `wall_normal` [0,0,1] and `wall_normal_reconstruction` [0,0,−1] contradict each other. They are the same normal in different frames.
- that the file gives two conflicting height references. They describe two different heights.

It also described 4.0's placeholder values under the heading "Different meaning", which the user said they did not understand.
How it was noticed: The agent rechecked while rewriting `docs/route_format.md` and wrote "Two corrections to what I told you last time". The heading was unclear, as the user's question showed.
Fix: Corrected in the agent's reply. The recommendation stayed, on other grounds (duplicated fields and placeholders).
How it was verified: Not applicable.
Evidence: transcript P/fb32f37f, 2026-12-03 22:18, 22:21, 23:03 UTC; transcript P/4d2f220f, 2026-12-03 23:24 UTC.
Status: DRAFT: needs team review

### 2026-12-03 · search · the spec's admissible heuristic could not guide the search
Tool: Claude Code
What the agent did: It implemented the admissible heuristic the spec asked for, then a tighter admissible bound.
What went wrong: Wrong approach for real routes; the heuristic came from the team's spec. At the start it estimated 1.2 against a real remaining cost of about 33, so A* behaved almost like Dijkstra. On wallC yellow, 600 states (15 minutes) reached only a path cost of 18.
How it was noticed: By the agent, from that run.
Fix: An opt-in "informed" heuristic (`planner/config.py:284-293`). It is not admissible:
- On the jug ladder it returned a beta 20% costlier than the admissible one (11.27 against 9.39).
- The user chose accuracy first, so admissible stays the CLI default and the API uses informed.
- The admissible search has never been run to completion on a real route.
How it was verified: On the ladder, admissible gave 9.39 (194 states, 136 s) and informed gave 11.27 (17 states, 19 s).
Evidence: transcript P/fb32f37f, 2026-12-03 21:43, 22:21, 23:03 UTC; `configs/real_routes.yaml`; README "Search heuristics".
Status: DRAFT: needs team review

### 2026-12-03 · tests · known-answer tests were adjusted until they passed
Tool: Claude Code
What the agent did: It wrote the known-answer tests the spec asked for.
What went wrong: Two tests failed against the model, and the test routes were changed rather than the model:
- **Synthetic sloper:** changed from incut −40° and a 30 mm lip to −30° and 35 mm, because even the default climber could not hold it (`tests/synthetic.py:24`).
- **Gap ladder:** the top went from 2.75 m to 2.6 m after a height sweep. From the start position (the tall climber's foot on a smear at 0.15 m), 2.75 m was out of reach for every climber (`tests/test_search.py:93-105`).

Also, `test_vertical_jug_ladder_goes_straight_up_hand_over_hand` passes even though the beta skipped rungs with a 1.05 m reach. The agent reported: "The test passes, but strictly speaking it isn't hand over hand."
How it was noticed: The tests failed, and the agent reported the changes.
Fix: As described above. Nobody checked whether the new values are realistic.
How it was verified: The tests pass.
Evidence: transcript P/fb32f37f, 2026-12-03 21:43 UTC and its context summary (21:22 UTC, "Errors and fixes"); `tests/synthetic.py:24`; `tests/test_search.py:74-106`.
Status: DRAFT: needs team review

### 2026-12-03 · statics · a polish step was tried and dropped
Tool: Claude Code
What the agent did: It added a polish step and `_near_feasible` to `planner/statics.py`.
What went wrong: Abandoned approach: the changes brought no benefit.
How it was noticed: By the agent.
Fix: Both were removed completely.
How it was verified: Not recorded.
Evidence: transcript P/fb32f37f, context summary 2026-12-03 21:22 UTC.
Status: DRAFT: needs team review

### 2026-12-03 · labels · the lock-off label fires on almost every hand move
Tool: Claude Code
What the agent did: It wrote rule-based technique labels with threshold parameters.
What went wrong: The lock-off label fired on almost every hand move. The elbows were bent 107–134°, and the threshold is 85°.
How it was noticed: The agent reported it to the user.
Fix: None. The threshold is unchanged (`planner/config.py:324`). It was not checked again after the straight-arm rule of 2026-12-08.
How it was verified: Not verified.
Evidence: transcript P/fb32f37f, 2026-12-03 21:43 UTC; `planner/config.py:324`.
Status: DRAFT: needs team review

### Claude chat · planner · smearing and volumes missing from the planner prompt
Tool: Claude chat
What went wrong: the first planner prompt allowed "smear" contacts but gave the
search no way to generate smear points, and did not mention volumes at all.
How it was noticed: we asked whether the planner considers smearing and volumes.
Fix: surface contacts (wall panels and volume faces) were added to the route
format and the planner prompt.
Evidence: team's Claude chat history
Status: DRAFT: needs team review

### Claude chat · planner · solver implementation advice reversed
Tool: Claude chat
What went wrong: Claude first suggested writing our own CEM/MPPI solvers, then
recommended using the stable-worldmodel library directly after our professor
pointed us to it and Claude read its documentation.
Evidence: team's Claude chat history
Status: DRAFT: needs team review

## 3. Hand diagnosis and verification

Newest first. The list of parts with no verification yet follows the entries.

### 2026-12-18 · tests · the test suite at the time of this backfill
Tool: Claude Code
What the agent did: Ran `python -m pytest -m "not slow"` while writing this log.
What went wrong: Nothing found.
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: 57 passed and 3 slow tests were deselected, in 14 s. The 3 slow search tests were not run today. Their last recorded pass was on 2026-12-10, with the 30° roll limit (about 6.5 min).
Evidence: this session; transcript A/ec55f07f, 2026-12-10 18:10 UTC.
Status: DRAFT: needs team review

### 2026-12-10 · storyboard check by the user · twisted poses
Tool: by hand (the user); the fix was made with Claude Code
What the agent did: Drew the planner's Blue V5 beta as a storyboard.
What went wrong: The beta contained a twisted pose with crossed arms. See section 2, "the sideways-tip limit allowed twisted poses".
How it was noticed: The user looked at the storyboard.
Fix: The sideways-tip limit went from ±60° to ±30° (54c8669).
How it was verified: Blue, yellow and green were replanned, and 60 tests passed (see the section 2 entry).
Evidence: transcript A/ec55f07f, 2026-12-10 17:24 UTC.
Status: DRAFT: needs team review

### 2026-12-10 · comparison with a human beta · video skeleton next to the planner's storyboard
Tool: Claude Code with MediaPipe and OpenCV; the climbing videos were recorded by hand
What the agent did: It overlaid a MediaPipe pose skeleton on the user's video of their Blue V5 ascent (`blue_v5_human_cut.mp4`, one of 8 human ascent videos in that folder). It then made a storyboard of the positions held. The user corrected the human states, and side-by-side storyboards of the human and the planner were made for the presentation.
What went wrong: The skeleton is missing in the crouched start and visibly wrong for a moment during the fast move at about 7 s. The agent checked 12 frames by eye.
How it was noticed: By the agent's frame check.
Fix: None recorded.
How it was verified: Visual comparison only. No measure compares the human and planner sequences.
Evidence: transcripts R/87428284 (2026-12-10 04:43-05:33 UTC) and R/bc805312 (13:51-18:30 UTC).
Status: DRAFT: needs team review

### 2026-12-09/10 · hold data → planner · measured grip features left Blue V5 with no route
Tool: Claude Code (app-repo sessions); browser test by the user
What the agent did:
- On 2026-12-09 it advised keeping `geometry_reliable` off: measured incut was negative on all 22 picked holds, and edge depth often exceeded how far the hold sticks out.
- The user chose to turn it on for the demo, and the agent changed hold_detection to do that.
What went wrong: The planner returned no_route ("no feasible start position") for Blue V5. Every measured hold reads as sloping; the start holds measure −34° and −44°.
How it was noticed: In the user's browser end-to-end test: the network response had status no_route (2026-12-10 02:11 UTC).
Fix and diagnosis: The agent worked from the user's ideas:
- It reproduced the failure.
- Only the two start holds and the 3.18 m hold block the beta.
- The user suggested correcting incut by camera tilt. The agent fitted incut ≈ −36.1° − 0.094 × tilt over the wall's 182 measured holds. With that correction the planner found a 5-move beta.
- Limits: the correction is fitted on the same data it is applied to, and it assumes a typical hold is flat. It is not checked against real holds.
- Whether and how the correction went into hold_detection is not visible from this repo (see Questions).
How it was verified: Planner reruns on test copies of the blue input, with flags or corrections changed one at a time.
Evidence: transcripts A/2ad13425 (2026-12-09 03:34-04:08 UTC) and A/ec55f07f (2026-12-10 02:11-04:43 UTC).
Status: DRAFT: needs team review

### 2026-12-08 · end to end · the planner API inside the full pipeline
Tool: Claude Code (session in the app repo), run from a prompt the planner session wrote
What the agent did: A layered test:
1. The planner API alone, on the three wall C routes.
2. hold_detection in replay mode → frontal-planner-input → planner, through the app's proxy.
3. A live GPU run of wall C photos through the proxy, driven by a script with no browser.
What went wrong:
- Layer 2 first failed because of the laptop's Node version.
- The app sent budget 100, ignored `contacts_after`, and had no 3D stick figure. These were fixed in the app repo.
How it was noticed: By the agent, while running the layers.
Fix: Node was upgraded, and the app was fixed in its own repo.
How it was verified:
- **Layer 1:** pass. The plans were identical to the saved `beta.json` files (moves, start, cost and joint positions): yellow 213 s, green 54 s, blue 152 s.
- **Layers 2 and 3:** pass. 8 of 8 holds were linked, with a 5-move beta including a double dyno. The live run took 377 s for 3D and 45 s for the plan.
- **Positions:** plan positions are within 3 cm of their holds in `wall.glb`. Applying `scene_scale` would have put them 18–23 cm off.
- **Not covered:** the screens (waiting, result, 3D view, no_route) were left for the user to check in a browser. The user did run browser tests on 2026-12-09 and 2026-12-10 (the two entries above), but no record shows a final screen check passing.
Evidence: transcript A/c1d15400, 2026-12-08 17:41, 18:04, 20:14 UTC; the test prompt in P/0393ef9f, 2026-12-08 16:13 UTC.
Status: DRAFT: needs team review

### 2026-12-08 · comparison with human betas · replaying the reference betas
Tool: Claude Code (`planner/reference.py`); the reference betas came from the user
What the agent did: It built `planner/reference.py` and `MoveModel.score_move`, which replay a human beta move by move with the planner's model.
- The user supplied references for blue, yellow and green.
- The user corrected blue from their own ascent: in step 1 both hands let go and the left hand catches ring 1; in step 5 the right hand goes to the small crimp.
What went wrong: The model rejected some human moves:
- **Before the scale fix:** blue step 1 was rejected as 5 cm out of reach. The agent asked whether the right hand really stays on the start, and the user's answer showed the reference was wrong there.
- **After the scale fix:** no rejections for reach. Yellow 14 of 14 and green 15 of 15 moves were accepted. After the straight-arm rule, yellow step 12 was rejected at 85% shoulder torque, a borderline case.
- **Blue after the hold-size rule:** three moves are still rejected:
  - the one-hand hang on ring 1 (104%);
  - the setup move after it;
  - the deadpoint catch on the top (95%).

  The user's 20 mm hang strength is unmeasured, and even +35 kg leaves the ring-1 hang at 83%.
How it was noticed: Through the replay tool.
Fix: The scale correction and hold rules (section 2). The three blue rejections remain open.
How it was verified: `tests/test_reference.py` checks the tool. The planner repeats only 3 of 13 (yellow) and 3 of 14 (green) of the user's placements in order. That says little, because those references touch every hold on purpose.
Evidence: transcript P/0393ef9f, 2026-12-08 04:05, 04:25, 05:12, 15:46 UTC; context summary 04:34 UTC; commit 21e25af; `results/wallC_2026-12-07/static/route_*/correct_betas/` (ignored by git).
Status: DRAFT: needs team review

### 2026-12-08 · climbing-sense review · each move checked against the route photos
Tool: Claude Code, prompted by the user
What the agent did: Reviewed every move of the yellow, green and blue betas against the user's route photos (`input/route_*.png`, hold_detection's numbered annotations).
What went wrong: It found moves a climber would not make (section 2, "the physics model accepted betas no climber would use"). It also found that hold `8d3e4c` appears in both yellow and green; the handoff note says it is a yellow and a green chip merged into one hold.
How it was noticed: The user asked whether the betas had been checked with climbing sense.
Fix: The hold rules of 2026-12-08 (section 2).
How it was verified: Reviewed again after the fix.
Evidence: transcript P/0393ef9f, 2026-12-08 05:50, 14:06, 15:46 UTC; `results/wallC_2026-12-07_scale_arms/review_claude.md` (ignored by git); `docs/planner_some_todo.txt` item 4.
Status: DRAFT: needs team review

### 2026-12-08 · scale · noticed by eye, measured against the LiDAR scan
Tool: by hand (the user noticed); Claude Code (the fit)
What the agent did: It fitted hold_detection's wall C holds to the Polycam LiDAR scan with a similarity transform. Blue matched on all 9 holds through `old_id`, with a scale of 0.902 and a shape match within 1.2 cm. Yellow, with 13 holds, gave 0.886. A 22-hold fit gave a bolt spacing of 0.1694 m, with a 3 cm mean residual.
What went wrong: See section 2, "the wall was about 10% too small".
How it was noticed: The user saw that the stick figure looked too big. The caveat in the user's blue reference file had noticed it too: "heights run 0.1 to 0.35 m lower".
Fix: The planner-side scale correction.
How it was verified: Against the LiDAR scan only. The LiDAR model is not ground truth either: its holds were separated by hand from a coarser scan.
Evidence: transcript P/0393ef9f, 2026-12-08 04:05 UTC; `planner/config.py:116-119`; README "Wall scale".
Status: DRAFT: needs team review

### 2026-12-07 · API vs CLI, and the GLB frame
Tool: Claude Code
What the agent did:
- Sent the yellow and green scenes through the HTTP API (uvicorn) and compared the results with the CLI's.
- Checked that the yellow and green holds lie on the wall C mesh (`wall_upright.glb`).
What went wrong: This frame check could not detect the 10% scale error (section 2).
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: The API and the CLI gave identical betas, and the holds are within 1.4 cm of the mesh.
Evidence: transcript P/0393ef9f, 2026-12-07 22:29 UTC; context summary 23:24 UTC; memory note `planner-run-practices`.
Status: DRAFT: needs team review

### 2026-12-07 · synthetic walls with known geometry
Tool: Claude Code
What the agent did: Wrote `tests/test_wall.py`:
- A ladder on a −20° plane gives one face, with a fit residual below 1e-6 and the wall angle within 0.5°.
- Holds on two faces at ±40°, meeting at an arête or an inside corner, give two faces with normals within 5°.
- The analytic gradient matches the numerical one within 1e-6.
What went wrong: Nothing found. The tests are synthetic only. Real wall angles have been compared only with hold_detection's normals, which hold_detection says are within about 3° of Polycam.
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: The tests pass.
Evidence: `tests/test_wall.py:64-121`; commit 51f2e8c; `docs/planner_some_todo.txt` item 3.
Status: DRAFT: needs team review

### 2026-12-07 · climbing knowledge and body data from the user
Tool: by hand (the user)
What the agent did: Turned the user's input into settings.
What went wrong: Not applicable.
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: What the user provided by hand:
- **Body measurements (ce38198):** weight 65 → 68 kg, leg length 0.90 → 0.85 m, weighted pull-up +20 kg. Height 1.70 m and arm span 1.72 m are unchanged from the placeholder.
- **Blue:** needs a dynamic move.
- **Blue reference:** corrected from the user's own ascent.
- **Rule:** "hang on straight arms, bend them only to move", which became `costs.w_bent_arm` (`planner/config.py:194-197`).
- **No dynos on easy routes** by default.
- **Blue's jump to ring 2 is acceptable**, because other climbers do it.
- **Yellow and green references:** they touch every hold on purpose.
- **Not provided:** the 20 mm hang strength. `max_hang_20mm_added_kg` is null in `bodies/me.json`, so the planner assumes +20% of body weight.
Evidence: commit ce38198; `bodies/me.json`; transcript P/0393ef9f, 2026-12-07 20:28 UTC and 2026-12-08 01:57, 03:33, 04:25, 05:35, 15:56 UTC.
Status: DRAFT: needs team review

### 2026-12-05 · scan quality · the user's explanation of the sloper bias
Tool: by hand (the user); recorded by Claude Code
What the agent did:
- On 2026-12-03 it diagnosed that the measured holds read as slopers, so the betas used only holds with default features.
- It also found that finish hold 013 was measured as a sloper facing sideways, with no finish position that could be held. It worked around this with `configs/real_routes.yaml` (`unreliable_above_height_m` 3.0).
What went wrong: The problem was in the scan data.
How it was noticed: By the user:
- They explained that their LiDAR scans make every grip hold a strong sloper, because the scanner can't see behind the lips.
- Earlier, they had written hold-by-hold notes in the blue 0.1 route file, for example "this is an undercling but the grip point would still be lost because the scan does not capture the space behind this undercling" and "foothold instead of a sloper".
Fix: The user's explanation is recorded in `docs/route_format.md`. The workaround is the 3.0 m rule.
How it was verified: Not verified against real holds.
Evidence: transcript H/6a6f2ffc, 2026-12-05 22:44 UTC; `99e2427:input/wallC_blue_holds.json` (flags); `docs/route_format.md:236-239`; transcript P/fb32f37f, 2026-12-03 21:43 UTC; `configs/real_routes.yaml`.
Status: DRAFT: needs team review

### 2026-12-03 · search tests on hand-made ladders
Tool: Claude Code
What the agent did: Wrote `tests/test_search.py` (slow tests):
- **Jug ladder:** static moves only, hands go up and alternate, and the beta ends at the goal.
- **Gap ladder:** from the start, the tall climber reaches the top rung statically and the short one does not, so the short one moves a foot first or jumps.
- **Overhang:** the same ladder costs more on a 30° overhang.
What went wrong: The fixtures were adjusted, and the ladder test passes even though rungs are skipped (section 2).
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: All 3 pass (last recorded run 2026-12-10). The heuristic comparison numbers are in section 2.
Evidence: `tests/test_search.py`; transcript P/fb32f37f, 2026-12-03 21:43, 23:03 UTC.
Status: DRAFT: needs team review

### 2026-11-24 · body and statics · derivative checks and known-answer pose tests
Tool: Claude Code
What the agent did:
- Checked the analytic Jacobian and the generalized-force Hessian against finite differences before building on them: J error 3e-10, H error 3e-7 (`tests/test_body.py:68`).
- Body tests: the segments match the measurements, the masses add up to body weight, and the standing height is right.
- Statics tests:
  - a four-point pose is in equilibrium;
  - a sloper costs more than a jug on a 30° overhang;
  - a weak climber can hold the jug but not the sloper;
  - an overhang costs more than a vertical wall;
  - the body stays in front of the wall.
- Schema tests: every data file validates, and a missing field, wrong units, an unknown version or a changed sign convention each fail.
What went wrong: These tests check internal consistency and orderings, not agreement with real climbers or real measurements. The sloper fixture was adjusted (section 2).
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: The tests pass.
Evidence: transcript P/ee031f6d, 2026-11-24 20:03 UTC; `tests/test_body.py`, `tests/test_statics.py`, `tests/test_schema.py`.
Status: DRAFT: needs team review

### 2026-12-03 (first evidence in git) · hand work · scanning and hold separation
Tool: other (Polycam on an iPhone with LiDAR; Blender), according to the team's Claude chat note
What the agent did: Nothing. This was hand work.
What went wrong: Not applicable.
How it was noticed: Not applicable.
Fix: Not applicable.
How it was verified: The walls were scanned by hand, and the holds were separated into named objects in Blender. In this repo, the schema 0.1 test route came from mesh-processing's `extract_holds.py`, run on `wallC_overhang_right_yellow_marked.glb` with hold objects named `yellow_v3_holds.001…013`. The scan dates are not in the repo.
Evidence: team's Claude chat history; `tests/data/wallC_yellow_holds.json` (header and `params`).
Status: DRAFT: needs team review

### Parts of the system with no verification yet

- **Metric scale of wall C.** The planner uses a bolt spacing of 0.1694 m, from a fit to the LiDAR scan. hold_detection's docs give 14.5–15.8 cm from the same kind of alignment. There is no tape measurement.
- **Hold heights and positions** compared with tape (README to-do "Check on real routes").
- **Measured grip features** (facing, incut, edge depth, two hands) compared with real holds. The tilt-based incut correction is fitted on the same wall it is applied to.
- **Default grip numbers.** None of these has been checked against real holds:
  - the hold-type table;
  - the size rule (25% of the smaller side, 10–50 mm);
  - 12 cm for a two-hand hold;
  - 20 cm for a hand and a foot on one hold;
  - "the top hold always takes two hands".

  See `planner/config.py:44-100` and `planner/schema.py:628`.
- **The generic "faces straight up" default** for unmeasured holds. Holds that open sideways then look good (section 2).
- **Strength model.**
  - Strength is estimated from body weight, and the 20 mm hang is unmeasured.
  - The 0.8 safety limit and the 0.9 launch limit are choices, not measurements.
- **Body model.**
  - Segment lengths and masses come from the Winter and de Leva tables and were not compared with the user's body.
  - Joint limits come from the first build; the 30° sideways-tip limit is a pick.
- **Contact physics:** friction coefficients (for example `mu_smear` 0.8), force cones, and the heel and smear capacity fractions.
- **Dyno physics:** push distance 0.45 m, catch distance 0.15 m and apex margin. Blue's dyno is checked only against the user's account of their climb.
- **Cost weights:** set by hand. `dynamic_penalty` 20 was chosen to match the user's style ruling. No reweighting makes the planner prefer the references.
- **Optimality.** The admissible search has never finished on a real route, and the API's informed search does not guarantee the cheapest beta.
- **Smear choice and volumes:** README to-dos. A volume is a single contact point.
- **Technique labels:** lock-off fires too often (section 2).
- **Walls other than wall C.** wallA black has no beta, and no other wall has been tried.
- **Other climbers on the real routes.** The 160 cm and 190 cm comparison was only run on the old 0.1 yellow scan (2026-12-03). No record shows them on the 5.0 routes.
- **The final demo's screens** (waiting, result, 3D stick figure, no_route): no record of a final check.
- **Double dynos to two different holds:** not generated yet.

## 4. Questions for the team

1. **Reference betas:** who wrote the blue, yellow and green "correct" betas
   (`results/wallC_2026-12-07/static/route_*/correct_betas/`)?
   - They say "climber_assumed: intermediate, about 1.75 m tall" and discuss the
     scan's classifier.
   - On 2026-12-08 the agent asked whether blue was "Claude's version that you
     edited". No direct answer is recorded; the user said the corrected moves are
     what they actually climbed.
2. **Scale:** which bolt spacing is right?
   - The planner uses 0.1694 m, from its 22-hold LiDAR fit. hold_detection's docs
     give 14.5–15.8 cm.
   - Was wall C's bolt spacing ever measured with a tape?
   - Does hold_detection's Dockerfile still say 0.1694? It was changed on
     2026-12-09, uncommitted at the time.
3. **Incut correction:** was a tilt-based incut correction committed in
   hold_detection, and with which numbers?
   - The transcript gives −36.1° − 0.094 × tilt (2026-12-10 04:43 UTC).
   - The slide legend says "measured + 37° + 0.07° × tilt" (16:57 UTC).
   - Was `MARK_MEASURED_RELIABLE` on for the final demo?
4. **Final demo:** did the browser check of the screens pass (waiting, result, 3D
   stick figure, no_route)? Which routes were shown live?
5. **54c8669:** the change was made on 2026-12-10 and committed on 2026-12-18 with
   the message "…for A star".
   - Was anything else changed or retested before the commit?
   - What is the `swm-solvers` branch for: the stable-worldmodel solvers from the
     chat entry? It has no other commits.
6. **Chat entry on smearing and volumes:** it says surface contacts (wall panels
   and volume faces) were added to the route format and the planner prompt.
   - This repo's `docs/route_format.md` has no such fields.
   - Volumes are a single centre point, and reviewing smears is still a README
     to-do.
   - Was that fix planned but never built, or done somewhere else?
7. **`docs/planner_some_todo.txt`:** did the user write it, or is it text from a
   hold_detection Claude Code session? The answer decides who made the false
   wall-normal claim.
8. **Dias's PR #1** came from the branch `codex/planner-http-api`. Was it written
   with OpenAI Codex?
9. **LLM baselines:** the user gave Claude the planner input JSON (it produced a
   decent beta) and the route photo (a bad beta). Are those outputs saved, and will
   they be compared with the planner's?
10. **README to-do "Load routes by hold_detection's API contract":** it is still
    unchecked, yet the end-to-end test planned scenes from frontal-planner-input.
    Is it done?
11. **Budgets:** the CLI default budget is 600 while the API's maximum is 500. The
    end-to-end session offered to lower it. Keep it or change it?
12. **`bodies/me.json`:** the height of 1.70 m and arm span of 1.72 m are the same
    as the old placeholder, and `_note` still says "PLACEHOLDER". Were they
    measured?
13. **6a495b5 (README) and fd42e23 / bcaa578 (.gitignore):** written by hand or by
    an agent? The memory says the agent rewrote the README's top on 2026-12-06
    (memory only, unconfirmed); no transcript in this folder covers that date.
14. **Memory only, unconfirmed:** the memory says the first session (2026-11-24)
    was killed because long searches ran next to other heavy commands. Is that
    right?
15. **Reviews:** were the agent's diffs reviewed by hand before each commit? The
    transcripts show the agent proposing commit batches, but no reviews.
16. **Lock-off label:** does it still fire too often after the straight-arm rule?

**Found in transcripts, but belonging to hold_detection's log (not added here):**
- **2026-12-07:** `geometry_reliable` was hard-coded false (`export.py:233`)
  (P/0393ef9f 20:03 UTC).
- **2026-12-07:** hold `3229e98d3e4c` is a yellow and a green chip merged into one
  hold (`docs/planner_some_todo.txt` item 4).
- **2026-12-08:** 2D and 3D hold IDs collide (`export.py:149`) (A/c1d15400 18:04 UTC).
- **2026-12-08:** the grip-feature step crashed on holds with no nearby wall points
  (A/c1d15400 21:40 UTC).
- **2026-12-10:** every measured incut is biased by about 35–40° (A/ec55f07f 03:51 UTC).
- **2026-12-10:** the agent called "edge deeper than the protrusion" impossible, then
  retracted it ("I was wrong to call it impossible") (A/ec55f07f 03:31 and 03:51 UTC).
