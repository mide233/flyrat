# BRIEF Vocabulary for Loop Closure

- `brief_pattern.yml`: 256-bit BRIEF sampling pattern (tracked in git, 7 KB).
- `brief_k10L6.bin`: Pretrained DBoW2 BRIEF vocabulary (58 MB, not tracked in git).
  - Local path: `build/vocab/brief_k10L6.bin`
  - RK3566 persistent path: `/userdata/flyrat/vocab/brief_k10L6.bin`

When `vocab_path` is empty or the file is absent, `flyrat::mapping::LoopMapper`
automatically falls back to compact direct ORB Hamming matching (zero vocabulary
RAM overhead).
