#!/usr/bin/env bash
# Auto-commit and push this repo. Cron runs it every 30 min while the Jetson is on (install: see README / CLAUDE.md).
#   - nothing changed and nothing unpushed -> does nothing
#   - changes -> runs test_claude.py; commits only if every test group passes (CLAUDE.md rule)
#   - refuses to commit likely secrets or files > 50 MB; never force-pushes, never rebases, never merges
# Log: runs/autopush.log (git-ignored).   Manual run: bash jetson/autopush.sh && tail runs/autopush.log
set -u
REPO="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$REPO/runs"
exec >>"$REPO/runs/autopush.log" 2>&1
exec 9>"/tmp/autopush-$(id -u).lock"
flock -n 9 || exit 0                       # previous run still going
cd "$REPO" || exit 1
ts() { date '+%F %T'; }
skip() { echo "$(ts) skip: $*"; exit 0; }
export GIT_SSH_COMMAND="ssh -o BatchMode=yes -o ConnectTimeout=15"
export GIT_TERMINAL_PROMPT=0

branch=$(git symbolic-ref --short -q HEAD) || skip "detached HEAD"
for f in rebase-merge rebase-apply MERGE_HEAD CHERRY_PICK_HEAD; do
  [ -e ".git/$f" ] && skip "git operation in progress ($f)"
done

if [ -n "$(git status --porcelain)" ]; then
  [ -n "$(git config user.email)" ] || skip "git user.email not set"
  if ! out=$(.venv/bin/python test_claude.py 2>/dev/null); then
    echo "$(ts) tests FAILED, not committing:"; echo "$out" | grep -E 'FAIL|passed'
  else
    git add -A
    bad=$(git diff --cached --name-only | grep -Ei '(^|/)\.env|\.pem$|\.key$|(^|/)id_(rsa|ed25519)|secret|credential|api_?key')
    big=$(git diff --cached --name-only -z | xargs -0 -r du -b 2>/dev/null | awk '$1 > 50e6 {print $2}')
    if [ -n "$bad$big" ]; then
      git reset -q
      skip "suspicious files, commit by hand or git-ignore them: $bad $big"
    fi
    git commit -q -m "auto: snapshot $(date '+%F %H:%M')" && echo "$(ts) committed $(git rev-parse --short HEAD)"
  fi
fi

if git rev-parse -q --verify "@{u}" >/dev/null; then
  ahead=$(git rev-list --count "@{u}..HEAD" 2>&1) || skip "FAILED: git cannot read the history (damaged repo? run git fsck): $ahead"
  [ "$ahead" -gt 0 ] || skip "nothing to push"
  git push -q origin "$branch" && echo "$(ts) pushed $branch" \
    || echo "$(ts) push FAILED (offline, or remote has new commits: run git pull --rebase by hand)"
else
  git push -q -u origin "$branch" && echo "$(ts) pushed new branch $branch" || echo "$(ts) push FAILED"
fi
