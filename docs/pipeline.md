# How a change lands

Every change to RobotGame reaches `main` through one path: a pull request, the CI
gate, and the merge queue. Nothing is merged by hand, and nothing is merged on
the strength of a run against a `main` that has moved since.

## The path

1. **Branch from `main` and open a pull request ready for review.** Drafts never
   enter the queue, and a draft that is marked ready starts a fresh run.
2. **CI builds and tests it.** `.github/workflows/ci.yml` builds Debug and
   Release with MinGW GCC, runs `bin/Debug/rgtests.exe` and
   `bin/Release/rgtests.exe`, and requires `tests: N checks, 0 failures` from the
   release run. That job is named `Build and test (MinGW GCC)`.
3. **Green puts it in the queue.** A `queue` job enables auto-merge, which on
   this repository means "enter the merge queue when the required checks pass".
   It merges nothing itself.
4. **The queue validates against current `main`.** It builds the queued commits
   merged into whatever `main` is at that moment and runs the same
   `Build and test (MinGW GCC)` check on that combined tree (`merge_group`).
5. **The queue merges.** On green the PR lands as a **merge commit**, and the
   next queued entry is validated and merged the same way.

## Merge commits, not squashes

`main` accepts merge commits only; squash and rebase merging are disabled at the
repository level so nobody does either by accident.

This is not a preference. A squash writes a new tree to `main` that does not have
the branch's commits in its history, so every branch based on the squashed one
loses its base: its commits are no longer ancestors, its diff re-includes
everything it already landed, and it has to be `rebase --onto`'d by hand, patch
by patch, through exactly the conflicts the squash created. A merge commit keeps
every branch's base reachable, so a plain `git pull` is the whole procedure.

## Why the queue exists

Without it, two green pull requests race. The first one merges and rewrites
`main`; the second was tested against a `main` that no longer exists, and either
merges a tree nobody tested or goes stale and needs a rebase. The queue removes
both: a pull request is only ever merged after the gate has passed on *its*
commits merged into current `main`, and entries merge one at a time, so no two
landings race.

## The release chain

One release per merge to `main`, never two and never zero:

- `.github/workflows/release.yml` runs on `push` to `main`, which a merge-queue
  merge fires normally (a merge performed with the Actions `GITHUB_TOKEN` does
  not, which is why this used to be a dispatch from the merge job);
- the release build recomputes the next version from `releases/latest` and
  refuses to publish a tag that is not newer, so two runs touching the same
  commit cannot both succeed;
- there is no second automatic path: the old `gh workflow run release.yml`
  dispatch is gone.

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

