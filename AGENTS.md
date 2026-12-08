# Research Engineering Rules

These rules apply to every research phase in this repository.

## Storage and permissions

- Store all large experiment data, MCAP files, build artifacts, replay logs, and research archives under `/media/ltc/新加卷/autoeagle/`. Do not move large data to the Ubuntu system disk or `/tmp` because of a sandbox permission failure.
- At the start of each session, check external-volume access. If the sandbox reports read-only access or a write fails, do not infer that the host filesystem is read-only. Request host-side execution permission, check the actual mount with `findmnt`, and perform a minimal uniquely named temporary-file create/read/delete test under the volume.
- If the host can write and only the sandbox is restricted, request the necessary elevated execution permission for builds, data writes, and replays; do not wait for the user to repeat the request. Where supported, request a narrow, reusable command-prefix authorization that matches the work.
- Do not force a remount or attempt filesystem repair. Report a blocker and request user action only after confirming the host filesystem is read-only, an NTFS/filesystem error exists, or a required operation needs user-provided `sudo` privileges.

## Repository boundaries and research records

- Maintain research code in `/home/ltc/flyagle/eskf_localizer`. Keep the production repository `/home/ltc/flyagle/auto-eagle` read-only and do not modify unrelated workspace files.
- Archive phase-specific experiment outputs under `/media/ltc/新加卷/autoeagle/<phase>/`; keep reusable source, configuration, tests, scripts, and concise phase conclusions in this repository.
- Preserve existing user changes. Make local Git commits when requested by the phase; do not push automatically.
- Record recurring environment, permission, and build issues together with reusable fixes in this file or the appropriate engineering document. Keep `AGENTS.md` limited to durable execution rules; put phase-specific methods, results, and decisions in the matching `RESULTS` document.

## Build and test

- After sourcing `/home/ltc/flyagle/auto-eagle/install/setup.bash`, the production
  `install/eskf_localizer/lib/libeskf_core.so` precedes the local build on
  `LD_LIBRARY_PATH` and shadows it at runtime. Export the active build directory
  first, e.g. `export LD_LIBRARY_PATH="<build-dir>:$LD_LIBRARY_PATH"`, before running
  any test or replay binary. Otherwise gtest binaries may report undefined symbols
  or crash at random from an ABI-mismatched library, which is not a code defect.
