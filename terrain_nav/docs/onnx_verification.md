# ONNX policy verification record

Date: 2026-12-01
Source repo: https://github.com/Dobot-Team/dobot_rover_simulation
Commit observed in file tree: `a0a3173` (2026-05-30)
Path: `dobot_rl_gym/logs/rough_dobot/exported/policies/policy_1.onnx`

## Result

| Field | Value |
|---|---|
| Size | 764,353 bytes |
| SHA256 | `23D0F713627BC2BB932FD9FF5B6F9BBB36B7EFDE1F66447C5C501A39DCD7ACCA` |
| Input | `obs`, shape `[1, 48]`, `tensor(float)` |
| Output | `actions`, shape `[1, 12]`, `tensor(float)` |
| onnxruntime | 1.23.2, CPUExecutionProvider |
| Dummy inference | ran successfully, output range [-0.982, 1.254] |

Not a Git LFS pointer (the API reported 764,353 bytes and the downloaded file matches).

## Notes

* `onnx` (the converter package) is not installed; `onnxruntime` is. Inference does
  not need the former.
* `InferenceSession.get_modelmeta()` does not expose the opset in this runtime;
  the plan's "record opset" item is therefore only partially satisfied. To obtain
  it, parse the model proto with `onnx` (not installed) or read the `opset_import`
  field directly from the protobuf. Deferred, not blocking.
* The 48-dim observation / 12-dim action layout matches `deploy_mujoco/deploy_dobot.py`:
  `obs[0:3]` lin vel, `[3:6]` ang vel, `[6:9]` gravity, `[9:12]` command,
  `[12:24]` joint pos, `[24:36]` joint vel, `[36:48]` previous action.

## Download caveat

The first download attempt via `Invoke-WebRequest` exited 0 but produced a 0-byte
file (connection dropped from `raw.githubusercontent.com` in mainland China).
`curl.exe -L --retry 2 --max-time 180` succeeded. Anyone re-fetching this should
verify the size and hash above before use.

## Status

R1 (plan v3 §16) is **closed**: the weights exist, load, and run.
