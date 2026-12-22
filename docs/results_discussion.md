# Results and discussion: A star and the world-model solvers

Status: 2026-12-22, DRAFT: needs team review (revised the same day after the
user's corrections). Written by Claude Code for the
course report, from the team's review of the betas and the numbers in
`results/planner_comparison_2026-12-22` (`results.csv`, `summary.md` and the
`analysis/` folder). The team's own judgments are marked as such; everything
else was measured. "A star" is written out so the asterisk does not break the
markdown; use A* in the report if you prefer.

## What we ran

- **Routes:** 7 routes on 4 walls. Wall C: yellow V3, green V1, blue V5.
  Wall B: pink, white. Wall D: white. Wall E: yellow.
- **Climber:** one body, `bodies/me.json`. Height 1.70 m and arm span 1.72 m
  are measured; the strength values are a typical climbing coach's profile
  scaled to this height and weight.
- **Planners:** A star, run once per route, and five solvers from the
  stable-worldmodel library: CEM, iCEM, MPPI, Predictive Sampling (PS) and the
  experimental augmented Lagrangian (auglag). Each solver ran with seeds 42, 67
  and 10. That makes 112 runs.
- **One shared model:** every planner uses the same moves, the same pose
  optimizer and the same cost. They differ only in how they search. The world
  model the solvers plan with is this hand-built physics model, not a learned
  one.
- **Jumps:** a jump stays in a beta only if the same planner, run again with
  jumps switched off, finds no static way up.

## Result 1: the planners do what they are built for, lowering the cost

| Planner | Reached the top | Median cost vs A star | Before the static check | Runs that cut both feet |
|---|---|---|---|---|
| A star | 7/7 | 1.00 | 1.00 | 0/7 |
| iCEM | 18/21 | 1.18 | 1.08 | 0/18 |
| PS | 16/21 | 1.47 | 1.07 | 4/16 |
| CEM | 19/21 | 1.50 | 1.16 | 5/19 |
| MPPI | 19/21 | 1.52 | 1.12 | 5/19 |
| auglag (experimental) | 12/21 | 1.85 | 1.80 | 0/12 |

- **A star reached the top on every route.**
- **The solvers' searches come close.** Before the static check they are
  within 7–16% of A star's cost (auglag excepted). Their final betas cost
  more, because the static check replaces their jumps with their own, longer
  static climbs.
- **A star is not optimal either.** It uses a weighted estimate, which is
  faster but not guaranteed to find the cheapest beta. 11 solver runs, all on
  yellow and blue, found a cheaper beta than A star's. iCEM was cheaper on blue
  with all three seeds and on yellow with two of three.
- **iCEM is the best solver.** It has the lowest cost of the solvers and never
  cut both feet. This matches the team's review of the seed-0 betas: "For all
  the solvers, I like the iCEM the best."
- **The new walls were harder for the solvers.** On wall B white the best
  solver run cost 1.45 times A star's, and auglag never reached the top. On
  wall E the best was iCEM at 1.36 times. A star reached the top on all four
  new routes.
- **Why runs failed:** every failure was a planner result: a dead end (auglag
  9, PS 4), the 40-move limit, or the 600 s time limit. None was a crash.

Measured by its own objective, the system works: it finds low-cost ways to
the top reliably. This says the search works. It does not say the model
describes climbing well.

## Result 2: the low-cost betas are not human betas

**The team's review.** One of us (the climber in `bodies/me.json`) climbed
every route in this study, all seven on walls B, C, D and E, and judged the
betas from that experience. The
judgment was that most of the betas in this comparison are not reasonable for
a human climber: in some positions the hands, feet and body are crossed and
tangled together, and the moves are not chosen for stability or elegance. For example, MPPI's
green and blue betas "don't make sense". The agent's own review of the wall C
seed-0 betas against the photos found similar moves: CEM cut both feet on
yellow and crossed its legs on green, and MPPI cut both feet to swap a heel on
green.

**Little overlap with the human betas.** On wall C, where we have human betas,
a planner's beta repeats only 15–44% of the human beta's hold placements in the
same order.

**The cost prefers the planners' betas to the human ones.** We replayed the
human betas with the same model (`analysis/human_replay_*.txt`):

| Route | Human beta | A star's beta | Cost per move, human / A star |
|---|---|---|---|
| yellow V3 | 14 moves, cost 86.0 | 6 moves, cost 35.3 | 6.1 / 5.9 |
| green V1 | 15 moves, cost 76.0 | 8 moves, cost 34.7 | 5.1 / 4.3 |
| blue V5 | 10 moves, 3 rejected by the model | 6 moves, cost 74.2 | - |

- **Fewer moves win.** Per move the costs are close. The human betas just use
  about twice as many moves, and the cost adds up move by move, so it rewards
  fewer, longer moves that skip holds. We acknowledge this as a difference in
  goals: the machine optimizes for fewer, longer moves, and a human climber
  does not climb that way.
- **Caveat:** the yellow and green human betas touch every hold on purpose, so
  they are longer than the shortest beta a human would use.
- **Blue:** the model rejects the human's opening one-hand catch on ring 1 and
  the last jump to the top. The catch would need 104% of what the model thinks
  the top hold can take, against a limit of 80%. So the human's way up is not
  possible in the model at all.

**Tangled bodies, measured.** By "twisted" we mean positions where the hands,
feet and body are crossed over each other, not a slight turn of the trunk to
reach higher. For every held position (the body after each move) we looked at
the front view of the wall (`analysis/limb_crossing.md`):
- **crossed hands:** both hands on holds, and the left hand more than 5 cm to
  the right of the right hand;
- **crossed feet:** both feet on holds or smearing, and the left foot more
  than 5 cm to the right of the right foot.

These two depend only on which limb goes on which hold, not on how our model
poses the body in between. So they can be compared fairly with the human
betas.

| Planner | Held positions | Hands crossed | Feet crossed | Hands or feet crossed | Runs with at least one |
|---|---|---|---|---|---|
| A star | 62 | 26% | 13% | 37% | 7/7 |
| iCEM | 179 | 15% | 17% | 29% | 15/18 |
| CEM | 273 | 25% | 17% | 39% | 18/19 |
| MPPI | 279 | 17% | 11% | 26% | 18/19 |
| PS | 246 | 26% | 19% | 39% | 15/16 |
| auglag | 132 | 18% | 12% | 27% | 9/12 |

On wall C we can set this against the human betas. Share of held positions
with crossed hands or feet:

| Route | Human beta | A star | iCEM | CEM | MPPI | PS | auglag |
|---|---|---|---|---|---|---|---|
| yellow V3 | 0% | 43% | 41% | 45% | 15% | 17% | 33% |
| green V1 | 13% | 33% | 34% | 57% | 35% | 68% | 40% |
| blue V5 | 0% | 43% | 6% | 17% | 18% | 18% | 7% |

- **The human betas almost never cross.** Two of the three never cross hands
  or feet. Green, which crosses in 2 of 15 positions, is the exception.
- **The planners cross in a quarter to two fifths of all held positions.**
  Almost every run of every planner has at least one such position.
- **Pose checks agree, but we do not lean on them.** We also checked, in the
  front view, whether the upper arms, forearms, thighs or shanks of the two
  sides cross. These checks find the same pattern (`analysis/limb_crossing.md`),
  but they depend on how our model poses the body, and they also fire on some
  human positions (half of the yellow human positions have the legs crossing
  in the model's pose). So we only report the two checks above.

**Why the bodies tangle.**
- **Nothing in the model looks at crossing.** No cost term or rule checks
  whether hands or feet cross. Only the joint limits stop it, and the limit on
  tipping sideways was already tightened once after a crossed-arms position
  (see the table of rules below).
- **Crossing can be the cheaper way.** A crossed position costs only what its
  joint torques and grip loads cost. Reaching across with the nearer hand can
  save a move, and the cost rewards fewer moves.

**Seeing it.** The report figures
`beta_grid/report_photo/<route>_part<k>.png` draw every beta on the real
frontal photo of the route, one row per planner and one column per move. The
tangled positions are easy to see there. See "Figures" below.

**What the cost does not contain.**
- **What it does check:** each held position must be in static balance, with
  every contact force inside its friction cone. Forces near the edge of the
  cone cost extra.
- **No stability margin:** nothing measures how much a position could be
  disturbed before it fails, for example a barn door when a foot slips.
- **No check on crossed or tangled limbs.**
- **No posture comfort** across the joint range.
- **No flow between moves,** which is what we would call elegance.

## Why we tuned weights by hand instead of learning them

**The data we have.**
- **Walls and routes:** 7 routes on 4 walls, all collected by hand. Each wall
  has photos and a 3D mesh (GLB); the holds of each route were picked by
  hand.
- **Human betas:** 3, all on wall C, written by the climber after climbing
  the routes, plus 8 videos of human ascents.
- **Labels:** the labels are our own judgments of whether the moves the
  machine suggests make sense. The judge is the climber in `bodies/me.json`,
  who climbed every route in this study. They are judgments of whole betas and
  single moves. They are not a labelled dataset of positions and moves.

**The model has more settings than we have examples.**
- **Settings:** `planner/config.py` has 124 numeric settings. 33 of them are
  in the cost and move groups (weights, penalties and limits); the contact,
  strength and pose limits add more. The solvers add 22.
- **Examples:** the 3 human betas have about 40 moves between them.
- **What learning would need:** fitting the weights from human betas (inverse
  optimization), or learning a cost or world model with machine learning,
  needs many more human betas. Ideally they would include body poses from
  video.

**Reweighting alone would not have been enough.**
- **Every term was larger for the human beta.** On 2026-12-07 we replayed the
  green human beta with the model of that time. Every cost term was larger
  for the human beta than for the planner's beta. So no positive weights on
  those terms make the human beta the cheaper one.
- **A new term was needed:** a cost on hand travel. With it, human-like betas
  became the cheaper ones, but then the search no longer reached the top
  within its budget.
- **So the fix would be new terms, not better weights.** That holds whether
  the weights are set by hand or learned.

**Each fix was a new rule.** Most of these were added after a beta looked
wrong to us:

| Date | What looked wrong | Rule added |
|---|---|---|
| 2026-12-08 | moves no climber would use | grip depth from hold size; two-hand holds by size; a hand and a foot share only holds of at least 20 cm; heel at most 15 cm below the hip |
| 2026-12-08 | holding on bent arms | a straight-arms-at-rest term |
| 2026-12-08 | bigger holds made dynos cheap again | a flat penalty on every dyno |
| 2026-12-10 | twisted, arm-crossing pose on blue | tipping sideways limited from ±60° to ±30° |
| 2026-12-21 | holds that open sideways read as good | opening direction measured in hold_detection; edge depth capped |
| 2026-12-21 | big dynos where a static way exists | "least dynamic move that works"; a static check after the search |
| 2026-12-21/22 | the solvers jumped from the start to the top | each planner gets its own static check; a jump stays only if no static way is found |
| 2026-12-21 | search too slow on the new route files | the search's estimate scaled by 1.4 |
| 2026-12-22 | the solvers shuffled their feet before matching (a hand aimed at bare wall got no hold) | a solver's hand takes the nearest allowed hold |

- **Each rule did its job, but there are more numbers now.** Each rule fixed
  the beta it was made for. Each is also one more number or rule that has to
  stay consistent with the others. The numeric settings grew from 104 in the
  first commit (2026-12-03) to 124 now.
- **The next terms are already known.** A stability term and an elegance term
  would be next.
- **This is our experience, not a proof.** We have no evidence that this
  growth never ends in general. On our seven routes, it had not ended.

## What we can and cannot claim

- **One body and seven routes.** Every result here is for one climber body on
  seven routes.
- **The judges are the team, and they knew the planners.** The page names the
  planner of each beta, so the review was not blinded.
- **One judge.** All the judgments come from one climber, who climbed every
  route. Written human betas exist only for the three wall C routes.
- **Crossing is measured from the holds, not from real poses.** The crossed
  hands and feet check uses which limb is on which hold, which is the
  human's own choice in the human betas. The checks on arms and legs use our
  model's poses, also for the human betas, so we do not rely on them.
- **The human betas are long on purpose.** The yellow and green human betas
  touch every hold.
- **The hold data has known gaps.** The hold geometry comes from photos and
  meshes that miss hidden surfaces. Rules make up for some of this (opening
  direction, the edge depth cap).
- **One model sets the cost and is judged.** The cost result shows the search
  works on this model. It cannot show that the model describes climbing.

## Future work

- **More human betas:** more betas with poses from video would let us learn
  the weights or a cost from data, and test whether that carries over to new
  walls.
- **A crossing term:** a cost or rule against crossed hands and feet would
  likely remove many tangled positions (not tested). It would also be one
  more hand-set weight or rule, which is the pattern described above.

## Figures

- **On the photo:** `results/planner_comparison_2026-12-22/beta_grid/report_photo/<route>_part<k>.png`
  (`python -m planner.photo_report`). Each route's beta is drawn on its real
  frontal photo. Left limbs are blue, right limbs red, and a dashed purple
  arrow shows the limb that moved. Holds are numbered as on the route photos.
- **How the body is placed on the photo.** For each photo we fitted a camera
  from holds seen both in the 3D model and in the photo (wall C: about 105
  holds; walls B, D, E: 33–125 holds), with a median error of 3–5 px on
  photos about 1,150–1,200 px wide.
- **How far off it can be.** On a route's own holds, small holds land within
  about 6 px. Large holds can be off by up to about 55 px (wall B pink),
  because the center of a large hold in 3D and the center of its box in the
  photo are not the same point.
- **Plain drawings:** `beta_grid/report/<route>_part<k>.png` are the same
  betas without the photo, and `<route>_moves.md` lists the moves.

