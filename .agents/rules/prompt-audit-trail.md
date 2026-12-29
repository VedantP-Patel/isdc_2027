---
trigger: always_on
description: Global Antigravity Memory — Generalized Prompt Audit Trail & Project Tracking Ruleset for all projects
---

# Global Rule: Prompt Audit Trail & Project Tracking

This rule is recorded in Antigravity global configuration (`~/.gemini/config/rules/`) and applies across all workspaces and newly initiated projects automatically without needing to be re-stated.

## Core Rules (Follow on Every Prompt)
Maintain five plain-text (`.txt`) tracking files inside `<project_root>/prompts/` written in natural English flow (no Markdown syntax inside `.txt` logs). **Always append new prompt entries to the end of each file** so history stays strictly chronological:

1. **`prompts/logger.txt`**: Report all changes made based on the prompt, including exact prompt timestamp, system design level changes, file structure updates, subtle feature/behavior adjustments, and verification results.
2. **`prompts/prompts.txt`**: Record the exact prompt with its timestamp and an **Intensity Score (`1–10`)** reflecting the scope and impact of the prompt on the project, followed by a **line-by-line answer** pairing each line/query of the prompt with what was done for that line in natural English.
3. **`prompts/architecture.txt`**: Document what changes to the project's architecture took place from the new prompt (components, data flow, interfaces, dependencies, storage, or explicit note if unchanged).
4. **Append-Only Ordering**: All new prompts and entries must always be appended to the **end** of each tracking file.
5. **`prompts/action.txt`**: After each prompt, it is mandatory to add an entry containing the exact sequence of actions required from the user side, including a simple explanation for each step and the exact command(s) to be run, for the total architecture to start functioning (or explicit confirmation when no manual step is required).
6. **`prompts/commands.txt`**: List all terminal/shell commands executed to fulfill the user's prompt, along with timestamps and outcomes.

## Project Initiation Requirement
Whenever a new project is initiated (or when a workspace lacks this ruleset):
1. Create `.agents/rules/prompt-audit-trail.md` in the project root with `trigger: always_on` containing these exact tracking attributes so the ruleset travels with the repository and is enforced locally as well.
2. Initialize `<project_root>/prompts/` with `logger.txt`, `prompts.txt`, `architecture.txt`, `action.txt`, and `commands.txt`, and record the initial prompt across all five files.
