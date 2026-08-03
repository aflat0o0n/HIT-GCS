# Rules for `temp/`

Working notes for in-flight investigations. Tracked in git (not gitignored), so
anything here is visible to the team — keep it accurate.

## `progress.md`

- **10 lines maximum.** Hard cap, including the heading.
- One bullet per fact. No headings, no prose paragraphs, no hypothesis sections.
- **Overwrite, never append.** Keep only what is still true.
- **Update on every commit**, in the same commit as the work it describes.
- Cite code as `file.py:line` so claims can be checked.
- Cover: status, verified, retracted, open. Omit any that are empty.
- Drop superseded reasoning entirely — do not stack a correction under a wrong
  answer. If a conclusion was published and is now wrong, say so in one
  `Retracted:` line naming the commit, then delete the reasoning.

## Content

- Record what was **verified**, not what was assumed. Mark untested theories as
  untested, or leave them out.
- No secrets, credentials, or connection strings.
