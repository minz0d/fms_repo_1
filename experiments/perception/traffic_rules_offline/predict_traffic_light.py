"""Classify one cropped traffic-light image with the AI Hub 188 checkpoint."""

import argparse
from pathlib import Path

import torch
from PIL import Image
from torch import nn
from torchvision import models, transforms


LABELS = ("red", "yellow", "green", "greenleft", "redleft")


class LegacyEarlyStopping:
    """Placeholder for the checkpoint's training callback key."""


class LegacyModelCheckpoint:
    """Placeholder for the checkpoint's training callback key."""


def load_classifier(checkpoint_path):
    # Read only tensors and the two known legacy callback keys.
    callback_keys = [
        (LegacyEarlyStopping, "pytorch_lightning.callbacks.early_stopping.EarlyStopping"),
        (LegacyModelCheckpoint, "pytorch_lightning.callbacks.model_checkpoint.ModelCheckpoint"),
    ]
    with torch.serialization.safe_globals(callback_keys):
        checkpoint = torch.load(checkpoint_path, map_location="cpu", weights_only=True)

    model = models.mobilenet_v2(weights=None)
    model.classifier = nn.Sequential(
        nn.Dropout(0.2),
        nn.Linear(model.last_channel, len(LABELS)),
    )
    weights = {
        name.removeprefix("fcn."): value
        for name, value in checkpoint["state_dict"].items()
        if name.startswith("fcn.")
    }
    model.load_state_dict(weights)
    return model.eval()


def classify_signal(model, image):
    # Match the package's datasets.py: 70x20 RGB pixels scaled to [0, 1].
    crop = image.convert("RGB").resize((70, 20), Image.Resampling.BICUBIC)
    sample = transforms.ToTensor()(crop).unsqueeze(0)

    with torch.inference_mode():
        probabilities = model(sample).softmax(dim=1)[0]
        score, label_index = probabilities.max(dim=0)

    return LABELS[label_index.item()], score.item()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--image", type=Path, required=True)
    args = parser.parse_args()

    model = load_classifier(args.checkpoint)
    with Image.open(args.image) as image:
        state, score = classify_signal(model, image)
    print(f"state={state} score={score:.4f}")


if __name__ == "__main__":
    main()
