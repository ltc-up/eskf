# ESKF integration main

- Check the current branch, commit and worktree state before editing. Keep
  source, generic configuration and core regression tests here. Put bag-specific
  calibration, experiments, replay tools, data and reports on the research
  branch or under the external ESKF data directory, not on main.
- Use the sole checkout at `~/flyagle/eskf_localizer` and the external
  `eskf_build/eskf-workspace` entry point. Do not create worktrees, duplicate
  checkouts or system-disk builds. Do not push without approval.
- Preserve sensor Header semantics, TF/lever arms, source arbitration and native
  freshness/activation gates. Verify the effective configuration and package
  prefixes; a build is not a replay or vehicle acceptance test.
- Add a focused regression for behavior changes; do not mix sim and real sensor
  parameters. Keep experiments, fault injection and map/pose substitutions off
  the integration main.
