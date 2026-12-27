"""Extract deterministic PPO actor weights for the C++ node at build time."""
import io
import json
import sys
import zipfile
from pathlib import Path

import torch

with zipfile.ZipFile(sys.argv[1]) as archive:
    meta = json.loads(archive.read("data"))
    if meta["policy_kwargs"]["activation_fn"] != "<class 'torch.nn.modules.activation.ELU'>":
        raise ValueError("Expected ELU policy")
    weights = torch.load(io.BytesIO(archive.read("policy.pth")),
                         map_location="cpu", weights_only=True)

layers = ["mlp_extractor.policy_net." + str(i) for i in (0, 2, 4)] + ["action_net"]
sizes = [32, 512, 256, 128, 8]
data = bytearray(b"CPG1")
for name, inputs, outputs in zip(layers, sizes, sizes[1:]):
    for key, shape in [("weight", (outputs, inputs)), ("bias", (outputs,))]:
        tensor = weights[name + "." + key]
        if tensor.shape != shape or not torch.isfinite(tensor).all():
            raise ValueError(name)
        data.extend(tensor.numpy().astype("<f4").tobytes())
Path(sys.argv[2]).write_bytes(data)
