# Transcripts

What each agent wrote and ran in round 1, one folder for each run, with the time since the run began. Long commands and outputs are cut. [`tools/make_transcripts.py`](../tools/make_transcripts.py) makes these pages from the full logs, which are attached to the [round 1 release](https://github.com/nabudahab/llm-cpu-bench/releases/tag/round-1).

**What is in them:** the agent's messages, its commands and edits, their outputs, and the operator's messages. The operator only ever sent the [prompt](../benchmark/PROMPT.md) and, after an interruption, the word "Continue".

**What is not:** the models' reasoning, which the agent programs keep encrypted or leave out, and the instructions that the agent programs add themselves.

**What was changed:** user names, private paths, machine names and hardware, network addresses, cloud regions and quotas, session ids, dates, times of day and messages about account limits were replaced with neutral words such as `cloud-machine`, `[id]`, `[time]` or `/home/user`. Nothing else was edited, so the agents' mistakes are still there.
