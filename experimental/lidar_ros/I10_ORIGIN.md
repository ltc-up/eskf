# Frozen external research overlay

Copied from the existing auto-eagle lidar_ndt working tree at the I10 start, preserving its user/I9 updates, plus the scoped I10 optional frontend/atomic/profiler/config_file additions. Parent HEAD dfea88095206855562aa6f49d922d5c477f80eb2; its initial working diff fingerprint is recorded in docs/i10p1/parent_restoration.json and archive reports/parent_before.diff. The parent repository was restored byte-for-byte after migration.

Build this directory only into the I10 archive using the provided external build script. Do not copy it over the production source. Default BUILD_GICP_EXPERIMENTS=OFF; explicit external overlay enables the independent G1/G2 library. Runtime config_file allows loading a complete archived YAML without editing auto-eagle files.
