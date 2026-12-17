# How a change lands

Every change to RobotGame reaches `main` through one path: a pull request and the
CI gate, merged as a merge commit by auto-merge. Nothing is merged by hand, and
a pull request that has not passed `Build and test (MinGW GCC)` cannot land at
all.

## The path

1. **Branch from `main` and open a pull request ready for review.** Drafts never
   enter the queue, and a draft that is marked ready starts a fresh run.
2. **CI builds and tests it.** `.github/workflows/ci.yml` builds Debug and
   Release with MinGW GCC, runs `bin/Debug/rgtests.exe` and
   `bin/Release/rgtests.exe`, and requires `tests: N checks, 0 failures` from the
   release run. That job is named `Build and test (MinGW GCC)`.
3. **Green enables auto-merge.** An `enqueue` job runs
   `gh pr merge <n> --auto --merge`, which on this repository merges the pull
   request as a **merge commit** as soon as its required checks pass. It merges
   nothing itself, so there is one path into `main` and one merge method.
4. **One merge method.** `main` takes merge commits only; squash and rebase
   merging are disabled at the repository level.

## Merge commits, not squashes

`main` accepts merge commits only; squash and rebase merging are disabled at the
repository level so nobody does either by accident.

This is not a preference. A squash writes a new tree to `main` that does not have
the branch's commits in its history, so every branch based on the squashed one
loses its base: its commits are no longer ancestors, its diff re-includes
everything it already landed, and it has to be `rebase --onto`'d by hand, patch
by patch, through exactly the conflicts the squash created. A merge commit keeps
every branch's base reachable, so a plain `git pull` is the whole procedure.

## The merge queue, and why it is not on

A merge queue is the right shape for this: it re-tests each queued entry merged
into current `main` and merges entries one at a time, so two green pull requests
cannot race. **It is not enabled here because GitHub will not enable it on a
repository owned by a personal account** — `POST /repos/.../rulesets` with a
`merge_queue` rule answers `422 Invalid rule 'merge_queue'` (verified
2026-12-17); the feature needs an organization on a plan that includes it.

What is in place instead, and what it does and does not give you:

- the required check `Build and test (MinGW GCC)` plus auto-merge means nothing
  lands untested, and it lands within seconds of going green, not an hour later;
- merge commits mean a pull request that goes stale only needs `git merge
  origin/main` and a push — never a `rebase --onto`, never a patch replay;
- `.github/workflows/ci.yml` already triggers on `merge_group`, so turning the
  queue on later is a repository setting, not a workflow change.

What it does not give you: a pull request is still tested against `main` as it
was when the run started. If `main` moves in those two minutes and the two
changes are incompatible, the second one still merges. Moving the repository
into an organization is what closes that gap.

## The release chain

One release per merge to `main`, never two and never zero, and it is started in
exactly one place:

- a merge performed by the auto-merge service fires **no** `push` workflow and a
  closed pull request starts no run either (both measured here on 2026-12-17:
  merges `b9523ec` and `bbb6220` started no run at all), so the job that enabled
  auto-merge waits for the merge and starts `release.yml` for the merge commit
  it produced — one start per merged pull request;
- `release.yml` keeps a `push` trigger and a `workflow_dispatch` trigger, but its
  first step stops when the commit is not on `main` or already carries its
  `vX.Y.Z` tag, so a second start for one merge can never publish twice;
- the release build recomputes the next version from `releases/latest` and
  refuses to publish a tag that is not newer.

## Working in a branch

- **Do not edit `premake5.lua`, `tests/main.c` or `tests/tests.h` to add a source
  file or a test case.** Sources are globbed and cases register themselves —
  see [BUILDING.md](BUILDING.md).
- **Pull, do not rebase.** `git pull` on `main` is enough because merges keep
  your base reachable. Rebase only if you want to, and then only your own branch.
- **Re-push to re-enter the queue.** If a pull request is ejected (a change in
  `main` touches the same lines), update the branch onto `main` and push; the
  gate runs again and it queues again.
- **A red required check means the gate has not passed.** Auto-merge is only
  enabled for a green pull request run, and the queue re-checks the combined
  tree anyway.

## Troubleshooting

- **`Expected — Build and test (MinGW GCC)` and nothing happens.** The pull
  request is not in the queue yet: auto-merge is only enabled after the
  pull-request run is green. Push to the branch, or re-run the failed job.
- **A required check is red on the queue entry but green on the pull request.**
  That is the queue doing its job: the pull request was tested against an older
  `main`, and the combined tree does not pass. Fix the branch against current
  `main` and push.
- **Ejected from the queue.** A change in `main` touched the same lines. Update
  the branch onto `main`, resolve it once, push, and it queues again.
- **Nothing merged and no run started.** The queue never validates a commit whose
  workflow does not handle `merge_group`; every branch that lands must carry the
  current `.github/workflows/ci.yml`, so rebase onto `main` after pulling.

