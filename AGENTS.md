# AGENTS.md

## Workflow and Efficiency Guidelines

Prioritize speed when debugging; when requirements are ambiguous or changes are complex, **confirm before acting** (for simple, unambiguous edits, act directly without unnecessary back-and-forth).

- Do not re-check already confirmed facts or repeatedly traverse the repository.
- Run independent checks **in parallel** whenever possible.
- Fix confirmed issues **directly**, skipping lengthy preambles.
- After modifying code, **build only the affected package(s)**; avoid running a full `colcon build` unless genuinely necessary.
- When a build fails, analyze only the newly introduced critical `error`s and ignore unrelated warnings.
- Confirm with the user before deploying to a robot, restarting services, or triggering real-hardware actions.
- **At the end of every conversation, tell me which model you used.**

---

## Coding and Modification Principles (Karpathy Guidelines + Project Constraints)

### 1. Think Before Coding
- **Never guess blindly or hide confusion**: When ambiguity or multiple interpretations exist, present the options and tradeoffs and confirm with the user rather than deciding silently.
- If a simpler approach exists, propose it directly; if requirements are unclear, stop and ask.

### 2. Simplicity First
- **Reuse existing logic**: Reuse existing logic wherever possible; never alter working logic just for "theoretical safety".
- **Avoid over-defensiveness**: For unlikely edge cases or concurrency issues, explain the probability and get user confirmation before adding guards; never bloat code for "theoretical safety".
- **Validate once at the boundary**: Validate external data once at the entry boundary; rely on the type system internally and forbid redundant checks across layers.
- **Avoid premature abstraction**: Write only the minimal code needed for the task. Keep single-use logic inline, do not extract unnecessary helpers prematurely, and do not add unrequested options or extensibility.
- **Control complexity**: Avoid `try/catch` unless necessary; keep logic in a single function if it is already clear rather than splitting it needlessly.

### 3. Surgical Changes
- **Touch only what must be changed**: Every change should trace directly to the user's request; do not "improve" or reformat unrelated adjacent code or comments, and do not refactor code that isn't broken.
- **Clean up only your own mess**: Remove only unused imports, variables, or functions introduced by your changes; if you spot pre-existing dead code, mention it without deleting it yourself.
- Match the file's existing code style.

### 4. Goal-Driven Execution
- Turn instructions into verifiable success criteria (e.g., "fix bug → reproduce first, then fix and verify"); for multi-step tasks, outline brief steps and their corresponding checks first.
- Iterate—edit, build, and test—until the build succeeds and the target behavior is verified; **if the same error remains unresolved after 3 consecutive fix attempts, stop and report.**

---

## Subagent policy

Do not spawn subagents by default.

For normal debugging, code search, compilation, testing, SSH operations,
and fixing build/runtime errors, perform the work directly in the main agent.

Do not spawn Explore or general-purpose subagents for tasks that can be
completed with grep, rg, find, reading files, or running commands directly.

Only use a subagent when:
- the task is genuinely independent and complex, or
- parallel investigation provides a clear benefit.

Never spawn multiple subagents for routine debugging.
