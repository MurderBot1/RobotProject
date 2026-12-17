# How a change lands

Every change to RobotGame reaches `main` through one path: a pull request, the CI
gate, and a merge commit. Nothing is merged by hand, and nothing lands without
passing `Build and test (MinGW GCC)`.

## The path

1. **Branch from `main` and open a pull request ready for review.** Drafts never
   merge, and a draft that is marked ready starts a fresh run.
2. **CI builds and tests it.** `.github/workflows/ci.yml` builds Debug and
   Release with MinGW GCC, runs `bin/Debug/rgtests.exe` and
   `bin/Release/rgtests.exe`, and requires `tests: N checks, 0 failures` from the
   release run. That job is named `Build and test (MinGW GCC)` and it is the
   required status check on `main`.
3. **Green enables auto-merge.** The `enqueue` job re-reads the pull request to
   confirm it is still open, not a draft, and based on `main` — the event payload
   is frozen when the run starts, so a run that began against `main` can finish
   after the pull request was retargeted at another branch. Only then does it
   call `gh pr merge <n> --auto --merge`. It merges nothing itself.
4. **GitHub merges it as a merge commit** once the required check is green.
5. **The same run starts the release.** A merge made by the auto-merge service
   fires no `push` workflow, so the job that watched the merge waits for it and
   dispatches `release.yml`. See [the release chain](#the-release-chain).

## Merge commits, not squashes

`main` accepts merge commits only; squash and rebase merging are disabled at the
repository level so nobody does either by accident.

This is not a preference. A squash writes a new tree to `main` that does not have
the branch's commits in its history, so every branch based on the squashed one
loses its base: its commits are no longer ancestors, its diff re-includes
everything it already landed, and it has to be `rebase --onto`'d by hand, patch
by patch, through exactly the conflicts the squash created. A merge commit keeps
every branch's base reachable, so a plain `git pull` is the whole procedure.

## What the gate guarantees, and what it does not

`main` is protected by a ruleset (`main landing pipeline`) that requires
`Build and test (MinGW GCC)` and forbids deleting or force-pushing the branch. So:

- **guaranteed:** nothing red lands, and it never lands as a squash;
- **guaranteed:** a pull request that conflicts with `main` cannot merge;
- **not guaranteed:** a pull request is tested against `main` as it was when its
  run started. If `main` moves in those minutes and the two changes are
  incompatible in a way git does not see, the second one can still merge. A
  merge queue is what closes that, and it cannot be enabled here (next section);
- **not guaranteed:** that the gate is the only way in. Anyone with write access
  can bypass a ruleset, and the ruleset's bypass list is the record of who may.

## Why there is no merge queue

A merge queue is the right shape for this: it re-tests each queued entry merged
into current `main` and merges entries one at a time. **It is not enabled because
GitHub will not enable it on a repository owned by a personal account** —
`POST /repos/.../rulesets` with a `merge_queue` rule answers
`422 Invalid rule 'merge_queue'` (verified 2026-12-17). The feature needs an
organization on a plan that includes merge queues.

`ci.yml` already handles the `merge_group` event, so moving the repository into
an organization and enabling the queue is a repository setting, not a workflow
change.

## The release chain

Every merge to `main` publishes a build. Exactly one release run is started per
merged pull request:

- a merge made by the auto-merge service fires **no** `push` workflow, and a
  closed pull request starts **no** run either (both measured here on
  2026-12-17), so the `enqueue` job waits for its merge and then dispatches
  `release.yml` for `main`'s head;
- `release.yml` also runs on `push` to `main` (a merge done by a person with
  their own token does fire `push`) and on a quarter-hourly schedule that
  publishes `main`'s head if it carries no tag yet — so a cancelled run or a
  landing nobody watched still ships within fifteen minutes;
- a run does nothing when the checkout is not on `main` or already carries its
  `vX.Y.Z` tag, and its concurrency group (`release`) is never cancelled, so one
  merge can never publish two releases;
- only the commit `main` points at is marked `--latest`; an older commit still
  ships, so no merge goes without a build, but it cannot displace the newest one
  in the updater's view;
- during a burst of merges, an intermediate commit can share its release with
  its successor: the release runs are serialised, so a run still waiting is
  replaced. Its code is inside the release that follows, and `latest` always
  tracks `main` once the burst settles — a missing tag is a fold, not a lost
  merge.

## Working in a branch

- **Do not edit `premake5.lua`, `tests/main.c` or `tests/tests.h` to add a source
  file or a test case.** Sources are globbed and cases register themselves — see
  [BUILDING.md](BUILDING.md). Run `premake5 gmake2` after adding a file; `make`
  alone does not rescan the tree.
- **Pull, do not rebase.** `git pull` on `main` is enough because merges keep
  your base reachable. Rebase only if you want to, and then only your own branch.
- **A stacked pull request is never merged for you.** One whose base is not
  `main` is skipped by the enqueue job on purpose; retarget it to `main` once the
  pull request it was stacked on has landed.
- **Keep a branch small and short-lived.** A pull request that lands within
  minutes needs no update at all; one that sits for an hour collects a
  `git merge origin/main` before it can land, because a merge commit is the only
  way a conflict is resolved here.
- **Re-push to retry.** If a pull request is `DIRTY` (a conflict with `main`),
  `git merge origin/main`, resolve it once, push; the gate runs again.

## Troubleshooting

- **A green pull request that never merges.** `gh pr view <n> --json
  mergeStateStatus`: `DIRTY` means it conflicts with `main`. `BLOCKED` means the
  required check has not passed on the current head. `BEHIND` is harmless: this
  repository does not require branches to be up to date.
- **`Expected — Build and test (MinGW GCC)` and nothing happens.** No run has
  started for that head. Push to the branch, or re-run the failed job.
- **A pull request merged into the wrong base.** Retarget it to `main` before it
  lands; if it already landed in the other branch, its commits are on that branch
  and a fresh pull request to `main` carries them across with a normal merge.
- **The release for a merge failed.** Re-run that run; the tag guard means a
  retry publishes once, and the quarter-hourly reconcile will publish `main`'s
  head if it is still untagged.
