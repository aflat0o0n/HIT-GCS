# Rules for `temp/`

Working notes, tracked in git. Multiple people commit here — keep entries
attributed and do not touch anyone else's.

## `progress.md` — one line per commit

Format, newest first:

```
- <short-hash> <author> — <what changed>
```

- **One line per commit.** What changed, not how you did it. No steps, no
  reasoning, no prose paragraphs.
- **Always include the short hash and the author.**
- **Update on every commit.**
- Keep the **10 most recent entries**; drop only the oldest past that.
- Cite code as `file.py:line` when a line is about specific code.
- Keep a short `Open:` list at the bottom for unfinished items.

## Recording the hash (important)

A commit's hash does not exist until the commit is made, and `--amend` changes
it — so you cannot write your own hash into your own commit. The log therefore
lags by one:

1. Commit the work.
2. Read its short hash (`git log -1 --format=%h`).
3. Add that line to `progress.md` and include it in your **next** commit, or in
   a small follow-up commit.

Never amend a commit just to insert its hash — the amended hash will be wrong.

## Multiple users

- **Never delete, reword, or re-attribute another contributor's entry.** Trim
  only the oldest lines when past 10, regardless of who wrote them.
- On a merge conflict in `progress.md`, **keep both sides**, then re-sort newest
  first and trim to 10.
- Author is the git author of the commit, not whoever is at the keyboard.

## Content

- Record what was **verified**, not assumed. Leave untested theories out, or
  mark them untested.
- Wrong entry already pushed? Add a new `retracted <hash>` line. Do not silently
  edit history.
- No secrets, credentials, or connection strings.
